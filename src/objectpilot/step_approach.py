"""Planner-driven approach: objectpilot.stepwise.StepPlanner flies the aircraft to a print.

THIS MODULE FLIES THE AIRCRAFT in `fly` mode. It uses objectpilot.step_flight's guarded
flight session unchanged: command allowlist, pre-flight checks, typed operator
confirmation, takeoff and climb, abort-and-land. After the climb, StepPlanner takes
over: each hover gives one observation (6 frames, 6 ToF replies, the state-stream yaw),
the planner chooses one SDK step command, the aircraft executes it and stops, and the
loop repeats until the planner reports an outcome. Then the aircraft lands.

    python -m objectpilot.step_approach simulate --episodes 300 --noise configs/tt_step_noise_measured.json --out runs/approach-sim
    python -m objectpilot.step_approach fly --class-name cup --weights models/yolo11s.pt --out runs/approach-01
    python -m objectpilot.step_approach fly --listen --weights models/yolo11s.pt --out runs/approach-02
    python -m objectpilot.step_approach fly --free-height --target-height-cm 100 --out runs/free-01
    python -m objectpilot.step_approach summary runs/approach-01/flight.jsonl

With --free-height the print may hang at any height: the planner searches one full turn on
each height level (170 cm, then 110 cm), then climbs or descends until the print will sit
on the image center at the stand-off, and approaches as before.

`simulate` runs the same loop, guards included, against objectpilot.stepsim's geometric
test world from stepsim.scenario starts, so its numbers compare directly with stepsim's.
Procedure and results: research/STEP_APPROACH.md.
"""
from collections import Counter
from dataclasses import asdict, replace
import argparse
import csv
import json
import math
from pathlib import Path
import sys
import time

from .step_flight import (Abort, FlightPlan, FlightSession, Recorder, SimAircraft, TelloAircraft, height_cm,
                          load_log, permitted_flight, terminal_confirm)
from .stepwise import StepConfig, StepObservation, StepPlanner, check_command

KEEPALIVE_S = 8.        # the aircraft lands by itself after 15 s without a command
STAND_OFF_M = .50       # November 13: moved in from 0.65 m on request
MINIMUM_M = .35         # planner minimum; it backs off below 0.40 and the flight layer aborts below 0.32
CAMERA_TILT_DEG = 10.5
HEIGHT_MARGIN_CM = (20., 30.)   # the flight layer aborts this far below and above the planner's height limits
# Search of the free-height flight. On November 24 the plain turn went the long way round to a print
# 43 degrees left of the start view, and a look with the print in 2 of 6 frames was dropped.
# 40 degree steps were tried in simulation and left out: 14 of 1200 flights not found, against 5.
FREE_SEARCH = dict(search_both_sides=True, glimpse=True)
# --fast. The December 3 arrival took 77 s from the climb to the stand-off: 35 s in 23 commands and
# 42 s in the looks after them, 2.6 s each while the print was small. Planner: one long step from
# far away, and no fine centering or levelling before the range is known. Flight layer: a look ends
# after three agreeing frames, and forward steps of 60 cm or more fly at 50 cm/s. The lateral and
# height tolerances near the wall stay: 6 cm sideways cost 5 points of simulated success.
FAST = dict(far_step_max_m=1.0, center_x_far=.10, level_range_tol_far=.12)
FAST_PLAN = dict(quick_frames=3, fast_speed_cm_s=50)


def approach_config(**fields):
    """StepPlanner settings for the approach flight."""
    return replace(StepConfig(), **{"stand_off_m": STAND_OFF_M, "minimum_m": MINIMUM_M, **fields})


def approach_plan(config=None, **fields):
    """Flight-layer limits for the approach: abort 3 cm inside the planner's own minimum.

    With a free-height config the flight climbs to the first search level, and the height
    limits sit HEIGHT_MARGIN_CM outside the planner's own.
    """
    plan = {"min_tof_m": MINIMUM_M-.03, "max_seconds": 240.}
    if config is not None and config.free_height:
        plan.update(height_cm=config.search_heights_cm[0], max_seconds=300., min_battery_takeoff=50,
                    min_height_cm=config.min_height_cm-HEIGHT_MARGIN_CM[0],
                    max_height_cm=config.max_height_cm+HEIGHT_MARGIN_CM[1])
    return replace(FlightPlan(), **{**plan, **fields})


def print_center_cm(height_cm, stand_off_m):
    """Print center height that sits on the image center at the stand-off (camera tilted down)."""
    return height_cm-100*stand_off_m*math.tan(math.radians(CAMERA_TILT_DEG))


def step_observation(row):
    box = tuple(row["box"]) if row["box"] is not None else None
    glimpse = tuple(row["glimpse"]) if row.get("glimpse") is not None else None
    return StepObservation(box, row["seen"], row["tof_m"], row["yaw"], row.get("conf"), height_cm(row["state"]),
                           glimpse)


def target_height_cm(obs, config):
    """Print-center height implied by one hover: lens height, forward ToF and the box position."""
    height = height_cm(obs["state"])
    if obs["box"] is None or obs["tof_m"] is None or height is None:
        return None
    cx, cy, _, h = obs["box"]
    if cy-h/2 < .02 or cy+h/2 > .98 or abs(cx-.5) > .25:      # cut at an edge, or the ToF ray is beside the print
        return None
    below = math.atan(2*(cy-.5)*math.tan(math.radians(config.vfov_deg)/2))
    return height-100*obs["tof_m"]*math.tan(math.radians(config.tilt_deg)+below)


class MemoryRecorder(Recorder):
    """Recorder that keeps rows in memory: simulated episodes whose logs are not written."""

    def __init__(self, clock=time.monotonic):
        self.rows, self.clock, self.t0, self.save_frames, self.path = [], clock, clock(), False, None

    def write(self, row, images=()):
        row = dict(t=round(self.clock()-self.t0, 2), **row)
        self.rows.append(row)
        return row

    def close(self):
        pass


class ApproachFlight(FlightSession):
    """Guarded flight whose mission is the StepPlanner loop."""

    def __init__(self, aircraft, plan, recorder, config=None, clock=time.monotonic, echo=print, choose_target=None):
        """choose_target: optional callable returning (label or None, attempt records), asked after
        the operator confirmed and before takeoff (objectpilot.voice.voice_chooser)."""
        super().__init__(aircraft, plan, recorder, clock, echo)
        self.config = replace(config or approach_config(), label=plan.label)
        self.planner = StepPlanner(self.config)
        self.last_command_at = None
        self.choose_target = choose_target

    def before_takeoff(self):
        if self.choose_target is None:
            return
        from .voice import save_wav
        label, records = self.choose_target()
        for record in records:
            row = {k: v for k, v in record.items() if k != "audio"}
            if "audio" in record and getattr(self.rec, "out", None) is not None:
                row["wav"] = f"voice-{record['attempt']}.wav"
                save_wav(self.rec.out/row["wav"], record["audio"])
            self.rec.write(dict(event="voice", **row))
        if label is None:
            raise Abort("no_target")
        self.set_target(label)

    def set_target(self, label):
        """Search for a different print: detector, flight plan and a fresh planner."""
        self.a.set_label(label)
        self.p = replace(self.p, label=label)
        self.config = replace(self.config, label=label)
        self.planner = StepPlanner(self.config)
        self.note(f"target: {label}")

    def fast_line(self):
        p, c = self.p, self.config
        if not c.far_step_max_m:
            return ""
        return (f"\n  [ ] Fast approach: while the print is far, one forward step of up to {100*c.far_step_max_m:.0f} cm"
                f" at {p.fast_speed_cm_s or p.speed_cm_s} cm/s; nothing between the aircraft and the wall")

    def checklist(self):
        p, c = self.p, self.config
        target = "the print you name after this confirmation" if self.choose_target else f"the {p.label} print"
        if c.free_height:
            levels = ", then ".join(f"{h:.0f} cm" for h in c.search_heights_cm)
            return f"""
FREE-HEIGHT APPROACH FLIGHT: StepPlanner searches for {target} on height levels ({levels}),
aligns its height on the print and flies to it (at most {p.max_seconds/60:.0f} minutes).
  [ ] Propeller guards on; nobody within 2 m of the flight path except the operator
  [ ] Floor lit and textured under the whole path (downward positioning); no table or chair under the path
  [ ] Aircraft on the floor 1.5-3 m from the wall, within about 45 degrees of the print's normal (any heading)
  [ ] Print center between {c.min_height_cm-10:.0f} and {c.max_height_cm-10:.0f} cm above the floor; tape-measure it for the log
  [ ] Wall flat and clear from the floor to {c.max_height_cm+20:.0f} cm around the print; 1 m clear around the path
  [ ] Ceiling and lamps above {c.max_height_cm+50:.0f} cm (the aircraft flies between {c.min_height_cm:.0f} and {c.max_height_cm:.0f} cm)
  [ ] Battery at least {p.min_battery_takeoff}% (70% or more for a two-level search); your hand on Ctrl+C (stop and land){self.fast_line()}
The planner stops {c.stand_off_m:.2f} m from the wall; the aircraft lands after the planner reports an outcome.
If this program freezes, the aircraft lands by itself 15 s after its last command.
Type "fly" to take off, anything else to cancel: """
        return f"""
PLANNER APPROACH FLIGHT: StepPlanner flies the aircraft to {target} (at most {p.max_seconds/60:.0f} minutes).
  [ ] Propeller guards on; nobody within 2 m of the flight path except the operator
  [ ] Floor lit and textured under the whole path (downward positioning)
  [ ] Aircraft on the floor 1.5-3 m from the wall, within about 45 degrees of the print's normal (any heading)
  [ ] Nothing between the aircraft and the wall; 1 m clear around the path; ceiling above {p.height_cm+60:.0f} cm
  [ ] Print center about {print_center_cm(p.height_cm, c.stand_off_m):.0f} cm above the floor (flight height {p.height_cm:.0f} cm by downward ToF)
  [ ] Battery at least {p.min_battery_takeoff}%; your hand on Ctrl+C (stop and land){self.fast_line()}
The planner stops {c.stand_off_m:.2f} m from the wall; the aircraft lands after the planner reports an outcome.
If this program freezes, the aircraft lands by itself 15 s after its last command.
Type "fly" to take off, anything else to cancel: """

    def send(self, command, kind, **extra):
        reply = super().send(command, kind, **extra)
        self.last_command_at = self.clock()
        return reply

    def mission(self):
        obs = self.last
        while True:
            decision = self.planner.decide(step_observation(obs))
            self.rec.write(dict(event="decision", phase=decision.phase, reason=decision.reason,
                                command=decision.command, outcome=decision.outcome))
            if decision.outcome:
                self.note(f"planner outcome: {decision.outcome} after {self.planner.commands} commands")
                return decision.outcome
            if decision.command is None:
                self.echo(f"{'':10}{decision.phase}: wait ({decision.reason})")
                if self.last_command_at is not None and self.clock()-self.last_command_at > KEEPALIVE_S:
                    self.query("battery?")
                    self.last_command_at = self.clock()
                obs = self.observe(f"wait:{decision.reason}")
                self.guard(obs)
                continue
            if not permitted_flight(decision.command):
                raise Abort(f"planner_command_refused: {decision.command}")
            reply, obs = self.move(decision.command, decision.phase, reason=decision.reason)
            self.planner.applied(decision.command, reply)


# -- summaries -------------------------------------------------------------------------------------
def flight_summary(rows):
    """Outcome, planner commands by phase and reason, ranges and the final observation of one flight."""
    end = next((r for r in reversed(rows) if r["event"] == "end"), {})
    decisions = [r for r in rows if r["event"] == "decision"]
    planned = [r for r in rows if r["event"] == "command" and "reason" in r]
    takeoff = next((r["t"] for r in rows if r["event"] == "command" and r["command"] == "takeoff"), None)
    airborne = [r for r in rows if r["event"] == "observe" and r["tag"] != "ground"]
    ranges = [r["tof_m"] for r in airborne if r["tof_m"] is not None]
    final = airborne[-1] if airborne else None
    summary = dict(outcome=end.get("outcome"), planner_outcome=next((d["outcome"] for d in reversed(decisions)
                                                                     if d["outcome"]), None),
                   planner_commands=len(planned), errors=sum(r["reply"] != "ok" for r in planned),
                   seconds_after_takeoff=None if takeoff is None else round(end.get("t", takeoff)-takeoff, 1),
                   commands_by_phase=dict(Counter(r["kind"] for r in planned)),
                   commands_by_reason=dict(Counter(r["reason"] for r in planned)),
                   waits=dict(Counter(d["reason"] for d in decisions if d["command"] is None and not d["outcome"])),
                   min_tof_m=min(ranges) if ranges else None,
                   final=None if final is None else dict(box=final["box"], tof_m=final["tof_m"], yaw=final["yaw"]),
                   steps=[[r["kind"], r["reason"], r["command"], r["reply"]] for r in planned],
                   time=time_summary(rows), vertical=vertical_summary(rows))
    if final is not None and "truth" in final:
        summary["final"]["truth"] = final["truth"]
    return summary


def time_summary(rows):
    """Where the seconds between the climb and the planner's outcome went: commands, and the looks after them."""
    out = dict(commands=0, commands_s=0., looks=0, looks_s=0., small_target_looks=0, small_target_looks_s=0.)
    previous, started = None, False
    for row in rows:
        if row["event"] == "decision":
            started = True
        elif started and row["event"] == "command" and row["kind"] not in ("land", "stop", "speed"):
            out["commands"] += 1
            out["commands_s"] += row.get("seconds") or 0.
        elif started and row["event"] == "observe" and previous is not None:
            gap = row["t"]-previous
            out["looks"] += 1
            out["looks_s"] += gap
            if row.get("detection", "full") != "full":
                out["small_target_looks"] += 1
                out["small_target_looks_s"] += gap
        if row["event"] in ("command", "observe", "decision"):
            previous = row["t"]
    return {k: round(v, 1) if isinstance(v, float) else v for k, v in out.items()}


def vertical_summary(rows):
    """Heights of one flight: every vertical step against the downward ToF, the print height the
    hovers imply (and its error against the taped height, if logged), and the final image row."""
    start = next((r for r in rows if r["event"] == "start"), {})
    known = {k: v for k, v in (start.get("planner") or {}).items() if k in StepConfig.__dataclass_fields__}
    config = replace(StepConfig(), **known)
    moves, before, pending, found = [], None, None, None
    for row in rows:
        if row["event"] == "observe":
            after = height_cm(row["state"])
            if pending is not None and before is not None and after is not None:
                verb, value = check_command(pending["command"])
                moves.append(dict(command=pending["command"], kind=pending["kind"], reply=pending["reply"],
                                  from_cm=before, to_cm=after,
                                  scale=round((after-before)*(1 if verb == "up" else -1)/value, 2)))
            pending, before = None, after
        elif row["event"] == "command" and row["command"].split()[0] in ("up", "down"):
            pending = row
        elif row["event"] == "decision" and found is None and row["phase"] != "search":
            found = before
    airborne = [r for r in rows if r["event"] == "observe" and r["tag"] not in ("ground", "takeoff", "climb")]
    heights = [h for h in (height_cm(r["state"]) for r in airborne) if h is not None]
    implied = [h for h in (target_height_cm(r, config) for r in airborne) if h is not None]
    seen = [r for r in airborne if r["box"] is not None]
    taped = start.get("target_height_cm")
    out = dict(free_height=config.free_height, moves=moves, found_at_height_cm=found,
               height_range_cm=[min(heights), max(heights)] if heights else None,
               implied_target_height_cm=None, taped_target_height_cm=taped, implied_minus_taped_cm=None,
               final_ey=round(seen[-1]["box"][1]-.5, 3) if seen else None,
               final_height_cm=heights[-1] if heights else None)
    if implied:
        middle = sorted(implied)[len(implied)//2]
        out["implied_target_height_cm"] = dict(n=len(implied), median=round(middle, 1), min=round(min(implied), 1),
                                               max=round(max(implied), 1))
        if taped is not None:
            out["implied_minus_taped_cm"] = round(middle-taped, 1)
    return out


def print_summary(summary, echo=print):
    echo(f"outcome {summary['outcome']} (planner: {summary['planner_outcome']}), "
         f"{summary['planner_commands']} planner commands, {summary['seconds_after_takeoff']} s after takeoff")
    echo(f"commands by phase: {summary['commands_by_phase']}")
    echo(f"waits: {summary['waits']}; closest ToF {summary['min_tof_m']}; final {summary['final']}")
    t = summary["time"]
    echo(f"time: {t['commands']} commands {t['commands_s']} s; {t['looks']} looks {t['looks_s']} s, of them "
         f"{t['small_target_looks']} with the target small or unseen {t['small_target_looks_s']} s")
    v = summary["vertical"]
    planned = [f"{m['command']} {m['from_cm']:.0f}->{m['to_cm']:.0f}" for m in v["moves"] if m["kind"] != "climb"]
    echo(f"height: flown {v['height_range_cm']} cm, target found at {v['found_at_height_cm']} cm, "
         f"final {v['final_height_cm']} cm with the box {v['final_ey']} from the image center (+ = below)")
    echo(f"vertical steps after the climb: {planned or 'none'}")
    echo(f"print center implied by the hovers: {v['implied_target_height_cm']}; taped {v['taped_target_height_cm']}"
         f" cm; implied - taped {v['implied_minus_taped_cm']} cm")


# -- simulation ------------------------------------------------------------------------------------
def simulate_episode(seed, plan, config=None, noise=None, log_dir=None):
    """One stepsim.scenario start through the full flight loop; true final pose scored as in stepsim."""
    from .stepsim import final_metrics, scenario
    free = (config or approach_config()).free_height
    s = scenario(seed, free)
    plan = replace(plan, label=s["label"])
    x, y, _, heading = s["pose"]
    aircraft = SimAircraft(seed+1_000_000, plan, noise, pose=(x, y, heading), prints=s["prints"])
    recorder = Recorder(log_dir, aircraft.clock, save_frames=False) if log_dir else MemoryRecorder(aircraft.clock)
    flight = ApproachFlight(aircraft, plan, recorder, config, clock=aircraft.clock, echo=lambda *a, **k: None)
    recorder.write(dict(event="start", mode="simulate", seed=seed, plan=asdict(plan), planner=asdict(flight.config),
                        target_height_cm=round(100*aircraft.target.z, 1)))
    outcome = flight.run(confirm=lambda text: True)
    recorder.close()
    row = dict(seed=seed, label=s["label"], start_distance_m=round(s["distance_m"], 3),
               start_view_deg=round(s["view_deg"], 1), start_heading_offset_deg=round(s["heading_offset_deg"], 1),
               outcome=outcome, commands=flight.planner.commands, observations=flight.observations,
               time_s=round(aircraft.world.time, 1), squared=flight.planner.squared,
               **final_metrics(aircraft.world, aircraft.target, outcome, flight.config.stand_off_m,
                               flight.config.minimum_m, free, aircraft.hover_z))
    return row, flight, recorder


def simulate(seeds, out, plan=None, config=None, noise=None, keep_logs=5, echo=print):
    from .stepsim import summarize_results
    out = Path(out)
    out.mkdir(parents=True, exist_ok=False)
    plan = plan or approach_plan(config)
    rows = []
    for k, seed in enumerate(seeds):
        log_dir = out/f"episode-{seed}" if k < keep_logs else None
        row, _, recorder = simulate_episode(seed, plan, config, noise, log_dir)
        if log_dir:
            (log_dir/"summary.json").write_text(json.dumps(flight_summary(load_log(recorder.path)), indent=1),
                                                encoding="utf-8")
        rows.append(row)
    summary = summarize_results(rows, (config or approach_config()).stand_off_m)
    with open(out/"episodes.csv", "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (out/"summary.json").write_text(json.dumps(dict(
        model="objectpilot.step_approach flight loop in the objectpilot.stepsim test world (not a flight model)",
        seeds=[seeds[0], seeds[-1]], plan=asdict(plan), noise=None if noise is None else asdict(noise),
        results=summary), indent=1), encoding="utf-8")
    echo(json.dumps(summary))
    return rows, summary


# -- command line ----------------------------------------------------------------------------------
def main(argv=None):
    from .stepsim import Noise, RESERVED_SEEDS
    parser = argparse.ArgumentParser(description="StepPlanner approach flight (see research/STEP_APPROACH.md)")
    sub = parser.add_subparsers(dest="mode", required=True)
    sim = sub.add_parser("simulate", help="the flight loop in the geometric test world; no network")
    fly = sub.add_parser("fly", help="FLY THE AIRCRAFT: StepPlanner approach to one print")
    show = sub.add_parser("summary", help="summarize a flight.jsonl")
    for p in (sim, fly):
        p.add_argument("--out", required=True)
        p.add_argument("--stand-off-m", type=float, default=STAND_OFF_M)
        p.add_argument("--minimum-m", type=float, default=MINIMUM_M,
                       help="planner minimum range; the flight aborts 3 cm inside it")
        p.add_argument("--max-seconds", type=float, default=None, help="default 240, with --free-height 300")
        p.add_argument("--free-height", action="store_true",
                       help="the print may hang at any height: search on height levels, then align on the box")
        p.add_argument("--search-heights", type=float, nargs="+", default=[170., 110.], metavar="CM",
                       help="free height: flight heights searched with one full turn each, in this order")
        p.add_argument("--min-height-cm", type=float, default=60., help="free height: lowest planner flight height")
        p.add_argument("--max-height-cm", type=float, default=190.,
                       help="free height: highest planner flight height; keep 50 cm below the ceiling")
        p.add_argument("--fast", action="store_true",
                       help="one forward step of up to 100 cm at 50 cm/s while the print is far, no fine centering "
                            "or levelling there, and looks that end after three agreeing frames")
        p.add_argument("--min-battery-takeoff", type=int, default=None,
                       help="refuse takeoff below this battery percentage (default 40, with --free-height 50)")
    sim.add_argument("--height-cm", type=float, default=154., help="test-world prints are centered at 145 cm")
    sim.add_argument("--episodes", type=int, default=300)
    sim.add_argument("--seed", type=int, default=60000)
    sim.add_argument("--noise", help="JSON of stepsim Noise fields, e.g. configs/tt_step_noise_measured.json")
    sim.add_argument("--keep-logs", type=int, default=5, help="write flight.jsonl for the first N episodes")
    fly.add_argument("--height-cm", type=float, default=160.,
                     help="flight height by downward ToF: about the print center + 100 x stand-off x tan 10.5"
                          " (not with --free-height, which starts on the first search level)")
    fly.add_argument("--target-height-cm", type=float, default=None,
                     help="tape-measured print-center height; logged for the summary, never used for control")
    fly.add_argument("--class-name", default=None, help="target label (default cup); not with --listen")
    fly.add_argument("--listen", action="store_true",
                     help="after the checklist, ask for the target by voice (laptop microphone) or typing")
    fly.add_argument("--vocabulary", default=None, help="voice vocabulary JSON (default configs/voice_targets.json)")
    fly.add_argument("--voice-models", default=None, help="folder with the Vosk models (default models/vosk)")
    fly.add_argument("--mic", type=int, default=None, help="microphone device index (default: system default)")
    fly.add_argument("--weights", default="models/yolo11s.pt")
    fly.add_argument("--confidence", type=float, default=.25,
                     help="detector threshold; search candidates below the planner's 0.45 are centered and re-checked")
    fly.add_argument("--imgsz", type=int, default=640, help="YOLO input size; small targets are also searched in crops")
    fly.add_argument("--far-weights", default=None,
                     help="second model used while the target is unseen or small, in place of the crops "
                          "(models/yolo11m.pt: the November 24 cup at 2.3 m in 17 of 18 frames, against 2)")
    fly.add_argument("--far-imgsz", type=int, default=960, help="input size of the --far-weights model")
    fly.add_argument("--host", default="192.168.10.1")
    fly.add_argument("--no-frames", action="store_true", help="do not save observed frames as JPEG")
    show.add_argument("log")
    a = parser.parse_args(argv)
    if a.mode == "summary":
        summary = flight_summary(load_log(a.log))
        print_summary(summary)
        (Path(a.log).parent/"summary.json").write_text(json.dumps(summary, indent=1), encoding="utf-8")
        return 0
    if Path(a.out).exists():
        parser.error(f"{a.out} already exists; logs are never overwritten, choose a new --out folder")
    if a.max_seconds is None:
        a.max_seconds = 300. if a.free_height else 240.
    if not (.30 <= a.minimum_m <= a.stand_off_m-.12 and a.stand_off_m <= 1. and 80 <= a.height_cm <= 200
            and 60 <= a.max_seconds <= 600):
        parser.error("need 0.30 <= minimum <= stand-off - 0.12, stand-off <= 1.0 m, 80-200 cm and 60-600 s")
    config = approach_config(stand_off_m=a.stand_off_m, minimum_m=a.minimum_m)
    plan = approach_plan(height_cm=a.height_cm, max_seconds=a.max_seconds, min_tof_m=a.minimum_m-.03)
    if a.free_height:
        if not (50 <= a.min_height_cm and a.min_height_cm+40 <= a.max_height_cm <= 200 and 1 <= len(a.search_heights) <= 3
                and all(a.min_height_cm <= h <= a.max_height_cm for h in a.search_heights)):
            parser.error("need 50 <= min-height, min-height + 40 <= max-height <= 200 cm, and 1-3 search heights "
                         "inside those limits")
        config = replace(config, free_height=True, search_heights_cm=tuple(a.search_heights),
                         min_height_cm=a.min_height_cm, max_height_cm=a.max_height_cm, **FREE_SEARCH)
        plan = approach_plan(config, max_seconds=a.max_seconds, min_tof_m=a.minimum_m-.03)
    if a.fast:
        config = replace(config, **FAST)
        plan = replace(plan, **FAST_PLAN)
    if a.min_battery_takeoff is not None:
        if not plan.min_battery+10 <= a.min_battery_takeoff <= 100:
            parser.error(f"need {plan.min_battery+10} <= min-battery-takeoff <= 100: the flight lands at {plan.min_battery}%")
        plan = replace(plan, min_battery_takeoff=a.min_battery_takeoff)
    if a.mode == "simulate":
        seeds = list(range(a.seed, a.seed+a.episodes))
        if a.episodes < 1 or seeds[0] < RESERVED_SEEDS.stop and seeds[-1] >= RESERVED_SEEDS.start:
            parser.error("seeds 10000-59999 belong to the PID/PPO simulator splits; use 60000 or higher")
        noise = None
        if a.noise:
            fields = json.loads(Path(a.noise).read_text(encoding="utf-8"))
            unknown = set(fields)-set(Noise.__dataclass_fields__)
            if unknown:
                parser.error(f"unknown Noise fields: {sorted(unknown)}")
            noise = replace(Noise(), **fields)
        simulate(seeds, a.out, plan, config, noise, a.keep_logs)
        return 0
    if a.listen and a.class_name:
        parser.error("--listen chooses the target by voice; leave out --class-name")
    if not sys.stdin.isatty():
        parser.error("fly needs an interactive terminal for the pre-flight confirmation")
    chooser, vocabulary = None, None
    if a.listen:
        from .voice import load_vocabulary, voice_chooser
        vocabulary = load_vocabulary(a.vocabulary)
        try:
            chooser = voice_chooser(vocabulary, a.voice_models, a.mic)   # loads before the network
        except RuntimeError as exc:
            parser.error(str(exc))
    plan = replace(plan, label=a.class_name or (next(iter(vocabulary)) if vocabulary else "cup"))
    aircraft = TelloAircraft(a.host, a.weights, plan.label, a.confidence, a.imgsz, far_weights=a.far_weights,
                             far_imgsz=a.far_imgsz, focus=a.fast)
    if vocabulary and not set(vocabulary) <= aircraft.labels:
        aircraft.close()
        parser.error(f"vocabulary labels {sorted(set(vocabulary)-aircraft.labels)} are not detector classes")
    recorder = None
    try:
        recorder = Recorder(a.out, save_frames=not a.no_frames)
        recorder.write(dict(event="start", mode="fly", plan=asdict(plan), planner=asdict(config),
                            weights=Path(a.weights).name, confidence=a.confidence, imgsz=a.imgsz,
                            far_weights=Path(a.far_weights).name if a.far_weights else None, far_imgsz=a.far_imgsz,
                            fast=a.fast,
                            target_height_cm=a.target_height_cm,
                            voice=dict(recognizer="vosk grammar", models=a.voice_models) if a.listen else None))
        ApproachFlight(aircraft, plan, recorder, config, choose_target=chooser).run(confirm=terminal_confirm)
    finally:
        aircraft.close()
        if recorder:
            recorder.close()
    if recorder:
        summary = flight_summary(load_log(recorder.path))
        print_summary(summary)
        (Path(a.out)/"summary.json").write_text(json.dumps(summary, indent=1), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

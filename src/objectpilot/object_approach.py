"""Object approach flight: objectwise.ObjectPlanner flown through step_flight's guarded FlightSession.

    python -m objectpilot.object_approach look --class-name bottle --out runs/object/look-bottle
    python -m objectpilot.object_approach fly --class-name bottle --out runs/object/01-bottle-table-2m
    python -m objectpilot.object_approach summary runs/object/01-bottle-table-2m/flight.jsonl
    python -m objectpilot.object_approach simulate --out runs/object-sim --noise configs/tt_step_noise_measured.json

`fly` takes off, searches for one real object on height levels, measures its range from the
box (objectpilot.objectwise) and stops in front of it. The flight layer is step_flight's:
allowlist, typed confirmation, battery, height and time limits, abort-and-land. One rule is
added for tables: the forward ToF beam may miss a small object, so nothing stops a step that
carries the aircraft over the table edge; when a horizontal move puts a surface under the
aircraft (the downward ToF height falls against the takeoff-relative height), the aircraft
flies that move back and lands (`surface_below`).

`look` never starts the motors: with the aircraft held or standing at a taped distance it
shows what the detector makes of the object, and the box height x range that the planner
would otherwise have to guess from the class.

Method, limits and the first flights: research/OBJECT_APPROACH.md.
"""
import argparse
from dataclasses import asdict, replace
import csv
import json
import math
from pathlib import Path
import sys
import time

import numpy as np

from .objectwise import OBJECT_HEIGHT_M, DEFAULT_HEIGHT_M, ObjectConfig, ObjectPlanner
from .step_approach import KEEPALIVE_S, MemoryRecorder, flight_summary
from .step_flight import (Abort, FlightPlan, FlightSession, Recorder, SimAircraft, TelloAircraft, height_cm,
                          load_log, permitted_flight, terminal_confirm)
from .stepwise import StepObservation, check_command, summarize

HEIGHT_MARGIN_CM = (20., 30.)   # the flight layer aborts this far below and above the planner's height limits
# A table or chair under the aircraft: takeoff-relative height minus downward-ToF height rises by
# this much over one horizontal move. Over open floor it changed by -3 to +5 cm per move or turn
# (November 14 - December 3 flights; the takeoff-relative height comes in 10 cm steps).
SURFACE_RISE_CM = 25.
DETECT_BOX_H = .085             # box height under which the print detector stopped finding the cup (November 24)
HORIZONTAL = ("forward", "back", "left", "right")


def object_config(**fields):
    return replace(ObjectConfig(), **fields)


def object_plan(config=None, **fields):
    """Flight-layer limits: climb to the first search level, abort 5 cm inside the planner's minimum range."""
    config = config or ObjectConfig()
    plan = dict(label=config.label, height_cm=config.search_heights_cm[0], min_tof_m=config.minimum_m-.05,
                max_seconds=300., min_battery_takeoff=50,
                min_height_cm=config.min_height_cm-HEIGHT_MARGIN_CM[0],
                max_height_cm=config.max_height_cm+HEIGHT_MARGIN_CM[1])
    return replace(FlightPlan(), **{**plan, **fields})


def class_height_m(config):
    return config.object_height_m or OBJECT_HEIGHT_M.get(config.label, DEFAULT_HEIGHT_M)


def detection_range_m(config):
    """Range at which an object of the class height is DETECT_BOX_H of the frame tall."""
    return class_height_m(config)/(2*math.tan(math.radians(config.vfov_deg)/2))/DETECT_BOX_H


def observation(row):
    box = tuple(row["box"]) if row["box"] is not None else None
    glimpse = tuple(row["glimpse"]) if row.get("glimpse") is not None else None
    return StepObservation(box, row["seen"], row["tof_m"], row["yaw"], row.get("conf"), height_cm(row["state"]),
                           glimpse)


def surface_cm(state):
    """Takeoff-relative height minus downward-ToF height: the height of whatever is under the
    aircraft, up to a constant. It rises over a table whether the TT then keeps its height above
    the floor (the ToF reading falls) or above the table (the aircraft climbs)."""
    tof, h = state.get("tof"), state.get("h")
    return h-tof if tof is not None and h is not None and 10 < tof < 600 else None


def rounded(value, digits=3):
    return None if value is None else round(float(value), digits)


class ObjectFlight(FlightSession):
    """Guarded flight whose mission is the ObjectPlanner loop."""

    def __init__(self, aircraft, plan, recorder, config=None, clock=time.monotonic, echo=print):
        super().__init__(aircraft, plan, recorder, clock, echo)
        self.config = replace(config or ObjectConfig(), label=plan.label)
        self.planner = ObjectPlanner(self.config)
        self.last_command_at = None
        self.surface_before = None      # surface_cm before the horizontal move being checked

    def checklist(self):
        p, c = self.p, self.config
        tilt = 100*c.stand_off_m*math.tan(math.radians(c.tilt_deg))
        levels = ", then ".join(f"{h:.0f} cm" for h in c.search_heights_cm)
        far = min(2.6, .8*detection_range_m(c))
        size = (f"taped {100*c.object_height_m:.0f} cm tall" if c.object_height_m
                else f"taken as about {100*class_height_m(c):.0f} cm tall until the flight has measured it")
        return f"""
OBJECT APPROACH FLIGHT: ObjectPlanner searches for the {p.label} on height levels ({levels}),
measures its range from the box and flies to it (at most {p.max_seconds/60:.0f} minutes). The {p.label} is {size}.
  [ ] Propeller guards on; nobody within 2 m of the flight path except the operator
  [ ] A light object that may fall over: an empty plastic bottle, a plush toy, a paper cup
  [ ] The {p.label} stands upright within 20 cm of the FRONT EDGE of its table or stool, its middle
      {c.min_height_cm-tilt:.0f}-{c.max_height_cm-tilt:.0f} cm above the floor; tape-measure that height and the start distance for the log
  [ ] Nothing else within 60 cm of it to the sides or in front, and no second {p.label} anywhere in view
  [ ] Aircraft on the floor {min(1.2, far-.3):.1f}-{far:.1f} m in front of the {p.label}, within about 30 degrees of straight ahead (any heading)
  [ ] Open floor under that whole path, lit and textured: no table, chair or box between the start and the stop
  [ ] 1 m clear around the path; ceiling and lamps above {c.max_height_cm+50:.0f} cm (the aircraft flies between {c.min_height_cm:.0f} and {c.max_height_cm:.0f} cm)
  [ ] Battery at least {p.min_battery_takeoff}%; your hand on Ctrl+C (stop and land)
The planner stops about {c.stand_off_m:.2f} m in front of the {p.label} (farther for a large one) and the aircraft lands there.
The forward sensor may not see a small object: the range is an estimate from the camera. Ctrl+C if it closes in.
If the downward sensor finds a surface under the aircraft, it flies the last step back and lands.
If this program freezes, the aircraft lands by itself 15 s after its last command.
Type "fly" to take off, anything else to cancel: """

    def send(self, command, kind, **extra):
        reply = super().send(command, kind, **extra)
        self.last_command_at = self.clock()
        return reply

    def move(self, command, kind, **extra):
        self.surface_before = (surface_cm(self.last["state"])
                               if command.split()[0] in HORIZONTAL and self.last is not None else None)
        return super().move(command, kind, **extra)

    def guard(self, obs):
        before, self.surface_before = self.surface_before, None
        after = surface_cm(obs["state"])
        if before is not None and after is not None and after-before > SURFACE_RISE_CM:
            step = self.last_sent
            verb, value = check_command(step)
            opposite = {"forward": "back", "back": "forward", "left": "right", "right": "left"}[verb]
            self.send(f"{opposite} {value}", "safety")
            raise Abort(f"surface_below: {after-before:.0f} cm under the aircraft after {step}")
        super().guard(obs)

    def mission(self):
        obs = self.last
        while True:
            planner = self.planner
            decision = planner.decide(observation(obs))
            seen = planner.box_range_m is not None
            self.rec.write(dict(event="decision", phase=decision.phase, reason=decision.reason,
                                command=decision.command, outcome=decision.outcome,
                                range_m=rounded(planner.range_m) if seen else None,
                                box_range_m=rounded(planner.box_range_m), goal_m=rounded(planner.goal_m) if seen else None,
                                tof_m=obs["tof_m"], tof_used=planner.tof_used, floor_used=planner.floor_used,
                                size_k=rounded(planner.size.k, 4),
                                size_sd=rounded(planner.size.sd), size_samples=len(planner.size.samples)-1))
            if seen:
                self.echo(f"{'':10}range {planner.range_m:.2f} m (box {planner.box_range_m:.2f}, ToF {obs['tof_m']})"
                          f" -> stop at {'-' if planner.goal_m is None else format(planner.goal_m, '.2f')};"
                          f" size k {planner.size.k:.3f} +-{100*planner.size.sd:.0f}%")
            if decision.outcome:
                self.rec.write(dict(event="size", **planner.size.report()))
                self.note(f"planner outcome: {decision.outcome} after {planner.commands} commands")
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
            planner.applied(decision.command, reply)


class ObjectSimAircraft(SimAircraft):
    """The same flight against objectpilot.objectsim's test world. No network."""

    def __init__(self, seed, plan, scene, noise=None, tof_cover=.06):
        """scene: an objectsim.scenario() dict (pose, things, supports, wall_x)."""
        from .objectsim import ObjectWorld
        rng = np.random.default_rng(seed)
        x, y, _, heading = scene["pose"]
        self.world = ObjectWorld(rng, (x, y, 0., heading), scene["things"], scene["supports"], scene["wall_x"],
                                 noise=noise, frames=plan.frames, speed_cm_s=plan.speed_cm_s, tof_cover=tof_cover)
        self.target = next(t for t in self.world.prints if t.label == plan.label)
        self.rng, self.airborne, self.battery, self.hover_z = rng, False, 88., None

    def observe(self, n, quick=0):
        w = self.world
        frames, replies = w.observe()
        above = w.z-w.surface_m()               # the downward ToF reads the table when it is underneath
        state = dict(yaw=w.imu_yaw(), tof=round(above*100) if w.z > .1 else 10., h=round(w.z*100),
                     bat=float(int(self.battery)), vgx=0., vgy=0., vgz=0., age_s=.05)
        truth = dict(x=round(w.x, 4), y=round(w.y, 4), z=round(w.z, 4),
                     heading_deg=round(math.degrees(w.heading), 2))
        return dict(frames=frames, tof=replies, tof_answered=len(replies), state=state, truth=truth)


# -- summaries -------------------------------------------------------------------------------------
def object_summary(rows):
    """step_approach.flight_summary plus what only an object flight has: the size and the two ranges."""
    summary = flight_summary(rows)
    looks = [r for r in rows if r["event"] == "decision" and r.get("box_range_m") is not None]
    size = next((r for r in reversed(rows) if r["event"] == "size"), None)
    start = next((r for r in rows if r["event"] == "start"), {})
    with_tof = [r for r in looks if r["tof_m"] is not None]
    final = looks[-1] if looks else None
    summary["object"] = dict(
        label=start.get("plan", {}).get("label"), taped=start.get("taped"),
        size=None if size is None else {k: size[k] for k in ("k", "sd", "samples")},
        object_height_cm=None if size is None else round(100*size["k"]*2*math.tan(math.radians(
            start.get("planner", {}).get("vfov_deg", 41.8))/2), 1),
        first_box_range_m=looks[0]["box_range_m"] if looks else None,
        final=None if final is None else dict(range_m=final["range_m"], box_range_m=final["box_range_m"],
                                              tof_m=final["tof_m"], goal_m=final["goal_m"]),
        hovers_with_target=len(looks), hovers_with_forward_tof=len(with_tof),
        hovers_tof_taken_as_object=sum(r["tof_used"] for r in looks),
        hovers_ranged_by_the_floor=sum(bool(r.get("floor_used")) for r in looks),
        # Box range against the forward ToF of the same hover: what the ToF sees of this object.
        box_range_and_tof=[[r["box_range_m"], r["tof_m"], r["tof_used"]] for r in with_tof])
    return summary


def print_object_summary(summary, echo=print):
    echo(f"outcome {summary['outcome']} (planner: {summary['planner_outcome']}), "
         f"{summary['planner_commands']} planner commands, {summary['seconds_after_takeoff']} s after takeoff")
    echo(f"commands by reason: {summary['commands_by_reason']}")
    echo(f"waits: {summary['waits']}; closest forward ToF {summary['min_tof_m']}")
    o = summary["object"]
    if o["size"]:
        echo(f"size: k {o['size']['k']} +-{100*o['size']['sd']:.0f}% (object about {o['object_height_cm']} cm tall) from "
             + ", ".join(f"{source} {k}" for source, k, _ in o["size"]["samples"]))
    echo(f"range: first seen at {o['first_box_range_m']} m by the box; final {o['final']}")
    echo(f"forward ToF: valid in {o['hovers_with_forward_tof']} of {o['hovers_with_target']} hovers with the target, "
         f"taken as the object in {o['hovers_tof_taken_as_object']}; [box range, ToF, used]: {o['box_range_and_tof']}")
    if o["taped"]:
        echo(f"taped: {o['taped']}")


# -- simulation ------------------------------------------------------------------------------------
def simulate_episode(seed, plan=None, config=None, noise=None, log_dir=None, tof_cover=.06, **scene):
    """One objectsim.scenario start through the full flight loop; true final pose scored as in objectsim."""
    from .objectsim import final_metrics, scenario
    s = scenario(seed, **scene)
    config = replace(config or ObjectConfig(), label=s["label"])
    plan = replace(plan or object_plan(config), label=s["label"])
    aircraft = ObjectSimAircraft(seed+1_000_000, plan, s, noise, tof_cover)
    recorder = Recorder(log_dir, aircraft.clock, save_frames=False) if log_dir else MemoryRecorder(aircraft.clock)
    flight = ObjectFlight(aircraft, plan, recorder, config, clock=aircraft.clock, echo=lambda *a, **k: None)
    recorder.write(dict(event="start", mode="simulate", seed=seed, plan=asdict(plan), planner=asdict(flight.config)))
    outcome = flight.run(confirm=lambda text: True)
    recorder.close()
    row = dict(seed=seed, label=s["label"], start_distance_m=round(s["distance_m"], 3),
               start_view_deg=round(s["view_deg"], 1), start_heading_offset_deg=round(s["heading_offset_deg"], 1),
               size_scale=round(s["size_scale"], 2), outcome=outcome, commands=flight.planner.commands,
               observations=flight.observations, time_s=round(aircraft.world.time, 1),
               size_k=round(flight.planner.size.k, 4), size_sd=round(flight.planner.size.sd, 3),
               **final_metrics(aircraft.world, aircraft.target, outcome, flight.config, aircraft.hover_z))
    return row, flight, recorder


def simulate(seeds, out, plan=None, config=None, noise=None, keep_logs=5, echo=print, tof_cover=.06, **scene):
    from .objectsim import summarize_results
    out = Path(out)
    out.mkdir(parents=True, exist_ok=False)
    rows = []
    for k, seed in enumerate(seeds):
        log_dir = out/f"episode-{seed}" if k < keep_logs else None
        row, _, recorder = simulate_episode(seed, plan, config, noise, log_dir, tof_cover, **scene)
        if log_dir:
            (log_dir/"summary.json").write_text(json.dumps(object_summary(load_log(recorder.path)), indent=1),
                                                encoding="utf-8")
        rows.append(row)
    summary = summarize_results(rows)
    with open(out/"episodes.csv", "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (out/"summary.json").write_text(json.dumps(dict(
        model="objectpilot.object_approach flight loop in the objectpilot.objectsim test world (not a flight model)",
        seeds=[seeds[0], seeds[-1]], tof_cover=tof_cover, scene=scene,
        plan=asdict(plan or object_plan(config)), planner=asdict(config or ObjectConfig()),
        noise=None if noise is None else asdict(noise), results=summary), indent=1), encoding="utf-8")
    echo(json.dumps(summary))
    return rows, summary


# -- look: the detector on the real object, motors off -----------------------------------------------
def look(aircraft, recorder, config, looks, ask=input, echo=print):
    """Observations with the aircraft held or standing still. Sends no flight command."""
    if aircraft.send("command", 5.) != "ok":
        raise Abort("no_sdk_mode")
    echo(f"battery {aircraft.send('battery?', 5.)}%")
    aircraft.start()
    tan_half_v = math.tan(math.radians(config.vfov_deg)/2)
    prior = class_height_m(config)/(2*tan_half_v)
    echo(f"Hold the aircraft level, lens toward the {config.label}. Each look: type the taped lens-to-object distance "
         f"in cm and Enter (Enter alone: no distance, q: quit).")
    for n in range(1, looks+1):
        answer = ask(f"look {n}/{looks} distance cm> ").strip().lower()
        if answer == "q":
            break
        try:
            distance = float(answer)/100 if answer else None
        except ValueError:
            distance = None
        raw = aircraft.observe(6)
        obs = summarize(raw["frames"], raw["tof"], config.label)
        row = dict(event="look", n=n, distance_m=distance, seen=round(obs.seen, 2), conf=rounded(obs.conf),
                   box=None if obs.box is None else [round(float(v), 4) for v in obs.box],
                   glimpse=None if obs.glimpse is None else [round(float(v), 4) for v in obs.glimpse],
                   tof_m=rounded(obs.tof, 4), detection=raw.get("detection"),
                   frames=[[[d[0]]+[round(float(v), 4) for v in d[1:6]] for d in f] for f in raw["frames"]])
        if obs.box is not None:
            row["class_range_m"] = round(prior/obs.box[3], 3)
            if distance:
                row["size_k"] = round(obs.box[3]*distance, 4)
                row["object_height_cm"] = round(100*row["size_k"]*2*tan_half_v, 1)
        recorder.write(row, raw.get("images", ()))
        if obs.box is None:
            echo(f"   not found (in {round(6*obs.seen)} of 6 frames{', glimpse' if obs.glimpse else ''}); forward ToF {row['tof_m']}")
        else:
            echo(f"   found in {round(6*obs.seen)} of 6 frames, confidence {obs.conf:.2f}, box height {obs.box[3]:.3f}"
                 f" -> {row['class_range_m']} m by the class height; forward ToF {row['tof_m']}"
                 + (f"; k = {row['size_k']} (object about {row['object_height_cm']} cm tall)" if distance else ""))


# -- command line ----------------------------------------------------------------------------------
def main(argv=None):
    from .stepsim import Noise, RESERVED_SEEDS
    parser = argparse.ArgumentParser(description="ObjectPlanner approach to a real object (see research/OBJECT_APPROACH.md)")
    sub = parser.add_subparsers(dest="mode", required=True)
    sim = sub.add_parser("simulate", help="the flight loop in the geometric test world; no network")
    fly = sub.add_parser("fly", help="FLY THE AIRCRAFT: ObjectPlanner approach to one object")
    see = sub.add_parser("look", help="motors off: what the detector and the forward ToF make of the object")
    show = sub.add_parser("summary", help="summarize a flight.jsonl")
    for p in (sim, fly, see):
        p.add_argument("--out", required=True)
    for p in (sim, fly):
        p.add_argument("--stand-off-m", type=float, default=ObjectConfig.stand_off_m)
        p.add_argument("--minimum-m", type=float, default=ObjectConfig.minimum_m,
                       help="planner minimum range; the flight aborts 5 cm inside it on a forward ToF reading")
        p.add_argument("--search-heights", type=float, nargs="+", default=list(ObjectConfig.search_heights_cm),
                       metavar="CM", help="flight heights searched with one turn each, in this order")
        p.add_argument("--min-height-cm", type=float, default=60., help="lowest planner flight height")
        p.add_argument("--max-height-cm", type=float, default=190.,
                       help="highest planner flight height; keep 50 cm below the ceiling")
        p.add_argument("--max-seconds", type=float, default=300.)
        p.add_argument("--min-battery-takeoff", type=int, default=50)
    for p in (fly, see):
        p.add_argument("--class-name", required=True, help="detector class of the object: bottle, cup, teddy bear, backpack, ...")
        p.add_argument("--object-height-cm", type=float, default=None,
                       help="tape-measured height of the object; without it the class height is the starting guess")
        p.add_argument("--weights", default="models/yolo11s.pt")
        p.add_argument("--far-weights", default="models/yolo11m.pt",
                       help="second model used while the target is unseen or small; 'none' for the crops instead")
        p.add_argument("--confidence", type=float, default=.25)
        p.add_argument("--imgsz", type=int, default=640)
        p.add_argument("--far-imgsz", type=int, default=960)
        p.add_argument("--host", default="192.168.10.1")
        p.add_argument("--no-frames", action="store_true", help="do not save observed frames as JPEG")
    fly.add_argument("--taped-height-cm", type=float, default=None,
                     help="tape-measured height of the object's middle above the floor; logged, never used for control")
    fly.add_argument("--taped-distance-cm", type=float, default=None,
                     help="tape-measured start distance to the object; logged, never used for control")
    see.add_argument("--looks", type=int, default=12)
    sim.add_argument("--episodes", type=int, default=300)
    sim.add_argument("--seed", type=int, default=60000)
    sim.add_argument("--noise", help="JSON of stepsim Noise fields, e.g. configs/tt_step_noise_measured.json")
    sim.add_argument("--keep-logs", type=int, default=5, help="write flight.jsonl for the first N episodes")
    sim.add_argument("--tof-cover", type=float, default=.06,
                     help="share of the forward ToF beam an object must fill to be read; 9: never, 0: always")
    sim.add_argument("--known-height", action="store_true", help="the planner is given each object's true height")
    show.add_argument("log")
    a = parser.parse_args(argv)
    if a.mode == "summary":
        summary = object_summary(load_log(a.log))
        print_object_summary(summary)
        (Path(a.log).parent/"summary.json").write_text(json.dumps(summary, indent=1), encoding="utf-8")
        return 0
    if Path(a.out).exists():
        parser.error(f"{a.out} already exists; logs are never overwritten, choose a new --out folder")
    config = ObjectConfig()
    if a.mode != "look":
        if not (.35 <= a.minimum_m <= a.stand_off_m-.15 and a.stand_off_m <= 1. and 60 <= a.max_seconds <= 600):
            parser.error("need 0.35 <= minimum <= stand-off - 0.15, stand-off <= 1.0 m and 60-600 s")
        if not (50 <= a.min_height_cm and a.min_height_cm+40 <= a.max_height_cm <= 200 and 1 <= len(a.search_heights) <= 3
                and all(a.min_height_cm <= h <= a.max_height_cm for h in a.search_heights)):
            parser.error("need 50 <= min-height, min-height + 40 <= max-height <= 200 cm, and 1-3 search heights "
                         "inside those limits")
        config = replace(config, stand_off_m=a.stand_off_m, minimum_m=a.minimum_m,
                         search_heights_cm=tuple(a.search_heights), min_height_cm=a.min_height_cm,
                         max_height_cm=a.max_height_cm)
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
        plan = object_plan(config, max_seconds=a.max_seconds, min_battery_takeoff=a.min_battery_takeoff)
        if a.known_height:
            from .objectsim import scenario
            rows = []
            Path(a.out).mkdir(parents=True)
            for seed in seeds:
                height = scenario(seed)["target"].height
                rows.append(simulate_episode(seed, plan, replace(config, object_height_m=height), noise,
                                             tof_cover=a.tof_cover)[0])
            from .objectsim import summarize_results
            summary = summarize_results(rows)
            (Path(a.out)/"summary.json").write_text(json.dumps(dict(known_height=True, results=summary), indent=1),
                                                    encoding="utf-8")
            print(json.dumps(summary))
            return 0
        simulate(seeds, a.out, plan, config, noise, a.keep_logs, tof_cover=a.tof_cover)
        return 0
    if a.object_height_cm is not None and not 3 <= a.object_height_cm <= 120:
        parser.error("object height between 3 and 120 cm")
    config = replace(config, label=a.class_name,
                     object_height_m=None if a.object_height_cm is None else a.object_height_cm/100)
    far = None if a.far_weights.lower() == "none" else a.far_weights
    for weights in (a.weights, far):
        if weights and not Path(weights).exists():
            parser.error(f"{weights} not found (--far-weights none flies with the first model and its crops)")
    if not sys.stdin.isatty():
        parser.error(f"{a.mode} needs an interactive terminal")
    plan = object_plan(config, max_seconds=getattr(a, "max_seconds", 300.),
                       min_battery_takeoff=getattr(a, "min_battery_takeoff", 50))
    if a.mode == "fly" and not plan.min_battery+10 <= plan.min_battery_takeoff <= 100:
        parser.error(f"need {plan.min_battery+10} <= min-battery-takeoff <= 100: the flight lands at {plan.min_battery}%")
    aircraft = TelloAircraft(a.host, a.weights, plan.label, a.confidence, a.imgsz, far_weights=far,
                             far_imgsz=a.far_imgsz)
    recorder = None
    try:
        if plan.label not in aircraft.labels:
            parser.error(f"{plan.label!r} is not a class of the detector")
        recorder = Recorder(a.out, save_frames=not a.no_frames)
        start = dict(event="start", mode=a.mode, plan=asdict(plan), planner=asdict(config),
                     weights=Path(a.weights).name, confidence=a.confidence, imgsz=a.imgsz,
                     far_weights=Path(far).name if far else None, far_imgsz=a.far_imgsz)
        if a.mode == "look":
            recorder.write(start)
            look(aircraft, recorder, config, a.looks)
            return 0
        recorder.write(dict(start, taped=dict(height_cm=a.taped_height_cm, distance_cm=a.taped_distance_cm,
                                              object_height_cm=a.object_height_cm)))
        ObjectFlight(aircraft, plan, recorder, config).run(confirm=terminal_confirm)
    except Abort as stop:
        print(f"stopped: {stop.reason}")
    finally:
        aircraft.close()
        if recorder:
            recorder.close()
    if a.mode == "fly" and recorder:
        summary = object_summary(load_log(recorder.path))
        print_object_summary(summary)
        (Path(a.out)/"summary.json").write_text(json.dumps(summary, indent=1), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

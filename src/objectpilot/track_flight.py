"""Approach one target, then follow it while it moves: objectpilot.track on the aircraft.

THIS MODULE FLIES THE AIRCRAFT in `fly` mode, and it is the only one that sends `rc`.
The approach is objectpilot.step_approach (stop-and-go, SDK step commands) with its arrival
changed (see APPROACH_LATERAL_TOL_M and the constants after it): it ends near the tracking
distance, 0.6 to 1.0 m from the wall for tracking at 0.9 m, instead of at 0.50 m within 5 cm,
and the target may be 10 cm off the optical axis and 10 cm off the arrival height. When its
planner reports `arrived`, this module:

1. backs off with one SDK step if the arrival is more than 10 cm inside the tracking distance;
2. only with `--probe` (the default until December 9; it takes 26 s, and three probes of this
   aircraft agree, see FLOWN_RESPONSE): probes the response to `rc`: one second of zero rc, then small opposite pulses on yaw,
   back/forward, up/down and left/right (20 units, up/down 30, for 0.9 s each with 1.8 s of zero after it), and
   after the yaw pulses and at the end a turn back to the heading of the wall normal; about 26 s in all.
   A channel that moves against its command, or more than three times the speed per unit of
   the December 3 flight (TrackConfig), ends the flight (`rc_sign_mismatch`,
   `rc_response_too_strong`); the measured speed per unit replaces the configured value, and a
   channel that answers more strongly gets its cap reduced by the same factor. A channel whose
   two pulses disagree, and left/right if the target moved meanwhile, keeps the configured value;
3. tracks: every 50 ms one `rc` command from objectpilot.track.TrackController, while a
   second thread runs the detector on the newest frame and a third polls the forward ToF.
   No hover, no waiting for a decision. A beep and a printed line mark the start.
   The controller gets the state yaw at which the aircraft faces the wall normal of the
   approach's ToF sweep, and keeps that heading while it slides after the target.

With two or more targets (`--targets 2 --listen`, or several `--class-name`) the approach is the
tour of objectpilot.tour: the prints are visited in order and the last one is tracked.

    python -m objectpilot.track_flight simulate --episodes 100 --free-height --noise configs/tt_step_noise_measured.json --out runs/track-sim
    python -m objectpilot.track_flight fly --free-height --class-name cup --weights models/yolo11s.pt --far-weights models/yolo11m.pt --out runs/track-01
    python -m objectpilot.track_flight summary runs/track-01/flight.jsonl

`fly` takes every option of `step_approach fly`, plus the --track-* options below.

Safety, on top of objectpilot.step_flight's (which stay in force): `rc` passes its own
allowlist (integers within +-40, the yaw within +-60). A sender thread repeats the newest command every
50 ms and sends zeros once that command is older than 0.35 s, so a stalled control loop stops
the aircraft. Tracking ends, zeros are sent and the aircraft lands on Ctrl+C, a stale state
stream, low battery, height out of bounds, forward ToF under 0.30 m for half a second, the
target lost for 8 s, a detector or video error, and the tracking time limit.

What this cannot do: if this program or the Wi-Fi link dies while a non-zero `rc` is in
effect, the aircraft keeps flying that command until it lands by itself 15 s after its last
command. At the speed caps that is up to about 5 m. Keep the room clear to that distance or
lower --track-speed.
"""
from collections import Counter
from dataclasses import asdict, replace
import argparse
import csv
import json
import math
from pathlib import Path
import statistics
import threading
import time

from .step_approach import ApproachFlight, MemoryRecorder, approach_config, approach_plan, flight_summary
from .stepwise import StepPlanner
from .tour import TourPlanner
from .step_flight import (Abort, FlightLink, Recorder, SimAircraft, TelloAircraft, clamp, height_cm, load_log,
                          permitted_flight)
from .track import Probe, TrackConfig, TrackController, box_offset, wrap

RC_LIMIT = 40           # largest rc value this module will send on left/right, forward/back and up/down
RC_YAW_LIMIT = 60       # and on yaw, which turns the aircraft in place
TICK_S = .05
TRACK_SECONDS = 60.
# Sideways tolerance of the approach before tracking. The planner's own 4 cm needs corrections
# smaller than the SDK's 20 cm step, made as a longer step and a 20 cm step back; on December 7
# (runs/track-04) the 20 cm steps travelled 15-17 cm, every pair overshot, and six pairs took
# 35 s. Tracking backs off to 0.9 m and centers the target itself.
APPROACH_LATERAL_TOL_M = .10
# Where the approach ends before tracking. Flown alone it stops 0.50 m from the wall within 5 cm;
# tracking then backed off to 0.9 m at once. On December 9 (runs/track-06) the last 10 of 23
# commands and 22 s went into that place: two steps forward, a height correction of 5 cm made as
# `down 20`, `up 25` (the first of which put the target out of view), and two pairs `back 20`,
# `forward 25` for 6 cm of distance; then `back 41`. For tracking the approach stops this much
# inside the tracking distance, where the probe's backward pulse stays in the forward ToF's 1.2 m,
APPROACH_INSIDE_M = .10
APPROACH_STAND_OFF_MAX_M = .85
# within this distance of it (one 20 cm step or more is a single command, less is a pair),
APPROACH_RANGE_TOL_M = .20
# and this far off the arrival height. The tracker holds the framing it starts with.
APPROACH_LEVEL_TOL_M = .10
# The look after every command of the approach. On December 10 (runs/demo-01) the 36 commands from
# the climb to tracking took 48 s and the looks after them 39 s: 0.5 s to settle, then six frames
# and six forward-ToF readings, 1.05 s in the median; deciding took 0.02 s. A tracking flight
# settles for less, ends a look after three frames that agree on the target (same place, same
# size, confidence 0.45 or more: a view that still moves does not pass, and the look goes on to
# six) and takes three ToF readings.
LOOK_SETTLE_S = .3
LOOK_QUICK_FRAMES = 3
LOOK_TOF_READINGS = 3
# The response of this aircraft to rc, used by `fly` without `--probe`: the median of its three
# probes, m/s per unit.
#                 forward/back   left/right   up/down    yaw (deg/s)
#   December 7    0.01225        0.01242      0.00574    0.58   (runs/track-04)
#   December 7    0.01325        0.01219      0.00556    0.42   (runs/track-05)
#   December 9    0.01158        0.01330      0.00778    0.44   (runs/track-06)
# Yaw keeps TrackConfig's 0.5: the probe's first pulse turns less than its second in every flight
# and its mean reads low; a steady 25-unit turn on December 3 gave 0.5.
# Another aircraft, or a doubt about this one: `--probe` measures again and checks the signs.
FLOWN_RESPONSE = dict(move=.01225, strafe=.01242, climb=.00574)
HARD_FLOOR_M = .30      # forward ToF under this for HARD_FLOOR_TICKS ends tracking; the controller backs away at 0.50
HARD_FLOOR_TICKS = 10


def permitted_track(command):
    """The flight allowlist plus `rc a b c d`: integers within +-RC_LIMIT, the yaw within +-RC_YAW_LIMIT."""
    parts = command.split()
    if len(parts) == 5 and parts[0] == "rc":
        try:
            return all(str(int(p)) == p and abs(int(p)) <= limit
                       for p, limit in zip(parts[1:], (RC_LIMIT, RC_LIMIT, RC_LIMIT, RC_YAW_LIMIT)))
        except ValueError:
            return False
    return permitted_flight(command)


class TrackLink(FlightLink):
    """SDK link that may also send bounded rc. Used only by this module."""

    def permitted(self, command):
        return permitted_track(command)

    def rc(self, values):
        command = "rc {} {} {} {}".format(*(int(v) for v in values))
        if not permitted_track(command):
            raise ValueError(f"not permitted: {command!r}")
        self.socket.sendto(command.encode("ascii"), (self.host, self.remote_port))   # rc is never answered


class TrackAircraft(TelloAircraft):
    """The delivered TT with the three tracking threads: detector, forward ToF, rc sender."""
    link_class = TrackLink

    def track_start(self):
        from .core import parse_ext_tof
        self._parse = parse_ext_tof
        self._stop, self._lock = threading.Event(), threading.Lock()
        self._done, self._tof, self._image, self.track_error = [], (None, None), None, None
        self._command = ((0, 0, 0, 0), time.monotonic())
        self._threads = [threading.Thread(target=f, daemon=True) for f in (self._vision, self._range, self._sender)]
        for thread in self._threads:
            thread.start()

    def _vision(self):
        try:
            while not self._stop.is_set():
                if self.video.error:
                    raise RuntimeError(self.video.error)
                sample = self.video.latest()
                if sample is None or sample.frame_id == self.last_frame_id:
                    time.sleep(.003)
                    continue
                self.last_frame_id = sample.frame_id
                found = self.detector.detect(sample.image, sample.captured_at, sample.frame_id)   # one pass, the near model
                boxes = [(d.cx, d.cy, d.width, d.height, d.confidence) for d in found]
                with self._lock:
                    self._done.append((sample.captured_at, boxes))
                    self._image = sample.image
        except Exception as exc:                     # reported by track_read: the flight ends tracking
            self.track_error = f"{type(exc).__name__}: {exc}"

    def _range(self):
        while not self._stop.is_set():
            try:
                reply, start, _ = self.link.request("EXT tof?", .4)
                self._tof = (self._parse(reply, start).distance_m, time.monotonic())
            except (TimeoutError, RuntimeError, OSError):
                pass
            self._stop.wait(.08)

    def _sender(self):
        zero = (0, 0, 0, 0)
        try:
            while not self._stop.wait(TICK_S):
                command, at = self._command
                self.link.rc(command if time.monotonic()-at <= .35 else zero)
        finally:
            for _ in range(4):
                try:
                    self.link.rc(zero)
                except OSError:
                    break
                time.sleep(.03)

    def rc(self, values):
        self._command = (tuple(int(v) for v in values), time.monotonic())

    def track_read(self):
        if self.track_error:
            raise Abort(f"tracking_input: {self.track_error}")
        now = time.monotonic()
        state = self.state()
        with self._lock:
            done, self._done = self._done, []
            image = self._image
        tof, at = self._tof
        return dict(now=now, yaw=state.get("yaw"), height_cm=height_cm(state), state_age=state.get("age_s"),
                    bat=state.get("bat"), tof=tof, tof_age=None if at is None else round(now-at, 3), detections=done,
                    image=image)

    def track_go(self):
        """Tracking begins: a beep, for whoever holds the target and cannot watch the terminal."""
        def beep():
            try:
                import winsound
                winsound.Beep(1200, 400)
            except Exception:           # no sound device, not Windows: the printed line remains
                pass
        threading.Thread(target=beep, daemon=True).start()

    def track_wait(self, seconds, since):
        time.sleep(max(0., seconds-(time.monotonic()-since)))       # one tick from the read, whatever the loop took

    def track_stop(self):
        self._stop.set()
        for thread in self._threads:
            thread.join(timeout=2.)


class SimTrackAircraft(SimAircraft):
    """Rehearsal: the approach in objectpilot.stepsim, the tracking in objectpilot.tracksim. No network."""

    def __init__(self, seed, plan, noise=None, pose=None, prints=None, response=None, motion=None):
        super().__init__(seed, plan, noise, pose, prints)
        self.response, self.motion, self.tw, self.trace, self.hold_m = response, motion, None, [], .9

    def clock(self):
        return self.tw.time if self.tw is not None else self.world.time

    def track_start(self):
        from .tracksim import TrackWorld
        w = self.world
        self.tw = TrackWorld(self.rng, w.pose, self.target, None, self.response, camera=w.camera, wall=True, time=w.time)
        self.tw.hold_m, self.going = self.hold_m, False

    def rc(self, values):
        if not permitted_track("rc {} {} {} {}".format(*values)):
            raise ValueError(f"not permitted: rc {values}")
        self.tw.rc(values)

    def track_read(self):
        read = self.tw.read()
        read.update(image=None, truth=self.tw.truth())
        if self.going:
            self.trace.append(read["truth"])
        return read

    def track_go(self):
        """The target starts to move now: after the probe, when the controller takes over."""
        self.tw.motion, self.tw.t0, self.going = self.motion or self.tw.motion, self.tw.time, True

    def track_wait(self, seconds, since):
        self.tw.advance(seconds)
        self.battery -= .008

    def track_stop(self):
        w, tw = self.world, self.tw
        w.x, w.y, w.z, w.heading, w.time = tw.x, tw.y, tw.z, tw.heading, tw.time
        w.min_clearance = min(w.min_clearance, tw.min_wall_m)
        w.z_low, w.z_high = min(w.z_low, tw.z_low), max(w.z_high, tw.z_high)
        self.tracked, self.tw = tw, None


def flown_response(config):
    """config with FLOWN_RESPONSE, as a probe that measured those values would leave it: the caps
    of a channel that answers more strongly than TrackConfig assumes shrink by the same factor."""
    probe = Probe()
    probe.result = dict(FLOWN_RESPONSE)
    return probe.apply(config)


def tracking_arrival(config, distance_m):
    """The planner settings of an approach that ends in tracking at distance_m (see the constants above)."""
    c = config
    return replace(
        c, lateral_tol_m=max(c.lateral_tol_m, APPROACH_LATERAL_TOL_M),
        stand_off_m=clamp(distance_m-APPROACH_INSIDE_M, c.stand_off_m, max(c.stand_off_m, APPROACH_STAND_OFF_MAX_M)),
        arrival_range_m=max(c.arrival_range_m, APPROACH_RANGE_TOL_M),
        level_tol_m=max(c.level_tol_m, APPROACH_LEVEL_TOL_M))


class TrackFlight(ApproachFlight):
    """The planner approach, then continuous tracking of the same target. With two or more targets
    (objectpilot.tour) the flight visits them in order and tracks the last one: the others are
    approached as in a tour flown alone, the last one to the tracking distance."""

    def __init__(self, aircraft, plan, recorder, config=None, clock=time.monotonic, echo=print, choose_target=None,
                 track=None, track_seconds=TRACK_SECONDS, probe=False, track_max_height_cm=None, **tour):
        """track_max_height_cm: how high the aircraft may climb while tracking (None: the planner's
        limit, 190 cm). The approach keeps the planner's."""
        self.track_distance_m, self.alone = (track or TrackConfig()).distance_m, None
        super().__init__(aircraft, plan, recorder, config, clock, echo, choose_target, **tour)
        self.p = replace(self.p, settle_s=min(self.p.settle_s, LOOK_SETTLE_S),
                         quick_frames=self.p.quick_frames or LOOK_QUICK_FRAMES,
                         tof_readings=self.p.tof_readings or LOOK_TOF_READINGS)
        if not self.targets:                            # a tour was set up by use_targets already
            self.alone = self.config
            self.config = self.arrival = tracking_arrival(self.alone, self.track_distance_m)
            self.planner = StepPlanner(self.config)
        c, track = self.arrival, track or TrackConfig()
        # December 10 (runs/demo-03): the print was raised to 2.0 m while the aircraft hovered at the
        # planner's 1.90 m; the up/down command was zero for 4 s and the print left the top of the frame.
        ceiling = c.max_height_cm if track_max_height_cm is None else track_max_height_cm
        self.track_config = replace(track, hfov_deg=c.hfov_deg, vfov_deg=c.vfov_deg, tilt_deg=c.tilt_deg,
                                    min_height_m=c.min_height_cm/100, max_height_m=ceiling/100)
        self.track_seconds, self.probe, self.controller = track_seconds, probe, None

    def use_targets(self, labels):
        """As ApproachFlight.use_targets, with the last target's approach ending at the tracking distance."""
        if self.alone is None:
            self.alone = self.config                    # the approach settings as flown without tracking
        self.targets = labels if len(labels) > 1 else None
        # The earlier targets keep their stand-off and its tolerance, and get the sideways and height
        # tolerances of the last one: on December 10 the first print's 4 cm cost two pairs of strafes
        # (12 s) and a pair `down 20`, `up 25` for 5 cm of height.
        first = replace(self.alone, label=labels[0], lateral_tol_m=max(self.alone.lateral_tol_m, APPROACH_LATERAL_TOL_M),
                        level_tol_m=max(self.alone.level_tol_m, APPROACH_LEVEL_TOL_M))
        self.arrival = tracking_arrival(replace(self.alone, label=labels[-1]), self.track_distance_m)
        if self.targets:
            self.config = first
            self.planner = TourPlanner(first, labels, self.transit_m, close_m=self.close_m, last_config=self.arrival)
        else:
            self.config = self.arrival
            self.planner = StepPlanner(self.arrival)
        self.detecting = None
        self.detect(labels[0], labels[1:])

    def checklist(self):
        t = self.track_config
        reach = RC_LIMIT*max(t.move_ms_per_unit, t.strafe_ms_per_unit)*15
        extra = f"""
AFTER THE ARRIVAL{' AT THE LAST TARGET' if self.targets or self.ask_count > 1 else ''} THE AIRCRAFT TRACKS THE TARGET FOR UP TO {self.track_seconds:.0f} s WITH rc COMMANDS (flown December 3 and 7):
  [ ] {'The last' if self.targets or self.ask_count > 1 else 'The'} approach ends {self.arrival.stand_off_m-self.arrival.arrival_range_m:.2f} to {self.arrival.stand_off_m+self.arrival.arrival_range_m:.2f} m from the wall; tracking holds {t.distance_m:.2f} m
  [ ] {f'Then it makes small test moves on every axis for {Probe().seconds:.0f} s: keep the target STILL' if self.probe else 'Tracking starts at the arrival, without test moves: keep the target STILL until then'}
  [ ] At the beep and the line "TRACKING: move the target", move it slowly (under 0.2 m/s), facing the aircraft
  [ ] {'It slides sideways with the target: ' if t.follow == 'strafe' else 'It turns toward the target and moves only forward and back: '}{t.leash_m:.1f} m clear on every side of the print, nothing sensed sideways
  [ ] Hold the print away from your body and face; the aircraft keeps {t.distance_m:.2f} m and backs away inside {t.stop_m:.2f} m
  [ ] Nothing on the floor where it can go: the height it reads is the distance to what is under it
  [ ] While tracking it climbs after the target up to {100*t.max_height_m:.0f} cm: ceiling and lamps above {100*t.max_height_m+50:.0f} cm
  [ ] If this program or the Wi-Fi dies, the aircraft flies its last command for up to 15 s (about {reach:.0f} m): room clear
  [ ] Battery 70% or more: approach, probe and tracking together take 2 to 4 minutes, and the flight lands at {self.p.min_battery}%
"""
        text = super().checklist().replace("the aircraft lands after the planner reports an outcome.",
                                           "on any outcome but `arrived` the aircraft lands.")
        marker = "Type \"fly\""
        return text.replace(marker, extra.lstrip("\n")+marker)

    def mission(self):
        c = self.arrival                # the start row of `fly` holds the settings of the approach flown alone
        self.note(f"approach before tracking: stand-off {c.stand_off_m:.2f} m within {c.arrival_range_m:.2f} m, "
                  f"sideways within {c.lateral_tol_m:.2f} m, height within {c.level_tol_m:.2f} m"
                  + (f"; tracked after the tour: {self.targets[-1]}" if self.targets else ""))
        outcome = super().mission()
        if self.targets:
            # A tour ends `arrived` only if every target was reached. The last one is tracked if the
            # aircraft is in front of it, whatever became of the others; the log says which.
            results = self.planner.results
            if not results or results[-1] != (self.targets[-1], "arrived"):
                return outcome
            if outcome != "arrived":
                self.note(f"tour ended {outcome}: {results}; tracking {self.targets[-1]}")
            return self.track()
        return self.track() if outcome == "arrived" else outcome

    # -- tracking ----------------------------------------------------------------------------
    def track(self):
        t = replace(self.track_config, label=self.p.label)
        arrival = self.last
        # The state yaw that faces the wall normal of the ToF sweep: the heading tracking keeps.
        normal, planner = arrival.get("yaw"), self.planner.inner if self.targets else self.planner
        if normal is not None and planner.squared and planner.normal_heading is not None:
            normal = wrap(normal+planner.normal_heading-planner.heading)
        if arrival["box"] is not None and arrival["tof_m"] is not None:
            k = arrival["tof_m"]*arrival["box"][3]
            if .12 <= k <= .50 and arrival["box"][1]-arrival["box"][3]/2 > .02 and arrival["box"][1]+arrival["box"][3]/2 < .98:
                t = replace(t, size_k=round(k, 4))                      # this target's own box height x range
        for _ in range(3):                                             # back off with SDK steps, as in the approach
            tof = self.last["tof_m"]
            if tof is None or tof >= t.distance_m-.10:
                break
            self.move(f"back {int(clamp(round((t.distance_m-tof)*100), 20, 60))}", "track_setup")
        self.note(f"tracking setup: size_k {t.size_k}, distance {t.distance_m} m, follow {t.follow}, ToF {self.last['tof_m']}, "
                  f"wall normal at yaw {normal} (yaw now {self.last.get('yaw')})")
        # The approach keeps its own time limit; tracking gets its probe, its seconds and a margin on top.
        # The flight layer lands 30 cm above the planner's height limit; while tracking, above tracking's.
        self.p = replace(self.p, max_seconds=self.clock()-self.started+self.track_seconds+45.,
                         max_height_cm=max(self.p.max_height_cm, 100*t.max_height_m+30.))
        self.guard_phase("track")
        self.a.track_start()
        try:
            return self._track(t, normal)
        finally:
            self.a.rc((0, 0, 0, 0))
            self.a.track_stop()

    def _guard(self, read, low):
        p = self.p
        if read["state_age"] is None or read["state_age"] > p.state_stale_s:
            raise Abort("state_stale")
        if read["bat"] is not None and read["bat"] < p.min_battery:
            raise Abort("battery_low")
        height = read["height_cm"]
        if height is None or not p.min_height_cm <= height <= p.max_height_cm:
            raise Abort("height_out_of_bounds")
        if self.clock()-self.started > p.max_seconds:
            raise Abort("time_limit")
        fresh = read["tof"] is not None and read["tof_age"] is not None and read["tof_age"] < .6
        low = low+1 if fresh and read["tof"] < HARD_FLOOR_M else 0
        if low >= HARD_FLOOR_TICKS:
            raise Abort("too_close")
        return low

    def _track(self, t, normal=None):
        probe = Probe(normal_deg=normal) if self.probe else None
        controller, started, low, box, box_at, seen, ticks, saved = None, None, 0, None, None, (None, None), 0, -1.
        outcome = "tracked"
        if probe is None:
            self.note("rc probe skipped: " + ", ".join(f"{k} {getattr(t, k)}" for k in (
                "yaw_dps_per_unit", "move_ms_per_unit", "strafe_ms_per_unit", "climb_ms_per_unit")))
        self.echo("Probing the rc response: keep the target still." if probe else "TRACKING: move the target.")
        while True:
            read = self.a.track_read()
            now = read["now"]
            low = self._guard(read, low)
            height_m = read["height_cm"]/100
            new_box = None
            for received_at, boxes in read["detections"]:
                if controller is not None:
                    used = controller.detect(received_at, boxes)
                else:                       # before tracking: the box that reads nearest the distance backed off to
                    used = min((b for b in boxes if b[4] >= t.min_conf), default=None,
                               key=lambda b: abs(math.log(box_offset(t, b)[0]/t.distance_m)))
                    # and is about as tall as the last one: a frame with only the sheet around the print
                    # boxed reads 0.7 m at 1.3 m, and the probe then takes its backward pulse for a forward one.
                    if (used is not None and box is not None and received_at-box_at < 1.
                            and not 1/t.size_gate <= used[3]/box[3] <= t.size_gate):
                        used = None
                if used is not None:
                    new_box, box, box_at = used, used, received_at
                    seen = box_offset(t, used)[:2]              # (metres ahead, metres right) of the lens
            tof = read["tof"] if read["tof_age"] is not None and read["tof_age"] < t.tof_fresh_s else None
            if controller is None:
                if probe is not None:
                    depth, side = seen if box_at is not None and now-box_at < .8 else (None, None)
                    command = probe.step(now, read["yaw"], height_m, tof, side, depth)
                    info = dict(mode="probe", axis=probe.plan[min(probe.k, len(probe.plan)-1)][0])
                if probe is None or command is None:
                    if probe is not None:
                        self.note(f"rc probe: {probe.result} (yaw deg/s, the others m/s, per unit); samples {probe.samples}")
                        if probe.failed:
                            raise Abort(f"rc_{probe.why}: {probe.failed}")
                        for text in probe.notes:
                            self.note(f"rc probe: {text}")
                        t = probe.apply(t)
                    controller = self.controller = TrackController(t, now, read["yaw"], height_m, normal)
                    if box is not None and now-box_at < .8:
                        controller.detect(box_at, [box])
                    started, probe = now, None
                    self.rec.write(dict(event="track_start", config=asdict(t)))
                    self.a.track_go()
                    self.echo("TRACKING: move the target.")
                    continue
            else:
                command, info = controller.step(now, read["yaw"], height_m, tof, read["tof_age"])
                unseen = now-started if info["age"] is None else info["age"]
                if info["mode"] in ("hover", "wait") and unseen > t.lost_s:
                    outcome = "target_lost"
                    break
                if now-started > self.track_seconds:
                    break
            self.a.rc(command)
            row = dict(event="track", rc=list(command), yaw=read["yaw"], height_cm=read["height_cm"],
                       tof_m=read["tof"], tof_age=read["tof_age"], state_age=read["state_age"],
                       box=None if new_box is None else [round(float(v), 4) for v in new_box],
                       frames=len(read["detections"]), **info)
            if "truth" in read:
                row["truth"] = read["truth"]
            image = read.get("image")
            if image is not None and self.rec.save_frames and new_box is not None and now-saved >= .5:
                import cv2
                folder = self.rec.out/"frames"
                folder.mkdir(exist_ok=True)
                row["image"] = f"track{ticks:05d}.jpg"
                cv2.imwrite(str(folder/row["image"]), image, [cv2.IMWRITE_JPEG_QUALITY, 80])
                saved = now
            self.rec.write(row)
            ticks += 1
            if ticks % 20 == 0:
                self.echo(f"{'':10}{info['mode']:<6} rc {command} | range {info.get('range_m')} | ToF {read['tof']} | "
                          f"height {read['height_cm']} | off the wall normal {info.get('heading')}")
            self.a.track_wait(TICK_S, now)
        self.note(f"tracking ended: {outcome} after {ticks} ticks")
        return outcome


# -- summaries -------------------------------------------------------------------------------------
def track_summary(rows):
    """What the tracking part of a flight did: modes, commands, detection rate, ranges, the probe."""
    ticks = [r for r in rows if r["event"] == "track"]
    if not ticks:
        return None
    run = [r for r in ticks if r["mode"] != "probe"]
    start = next((r for r in rows if r["event"] == "track_start"), None)
    probe = next((r["text"] for r in rows if r["event"] == "note" and r["text"].startswith("rc probe")), None)
    out = dict(probe=probe, probe_s=round(sum(r["mode"] == "probe" for r in ticks)*TICK_S, 1),
               seconds=round(run[-1]["t"]-run[0]["t"], 1) if run else 0.,
               modes=dict(Counter(r["mode"] for r in run)),
               detections_per_s=round(sum(r["box"] is not None for r in run)/max(1e-6, len(run)*TICK_S), 1) if run else None,
               config=None if start is None else {k: start["config"][k] for k in (
                   "follow", "distance_m", "size_k", "feed_forward", "latency_s", "yaw_dps_per_unit", "move_ms_per_unit",
                   "strafe_ms_per_unit", "climb_ms_per_unit")})
    if run:
        rc = [r["rc"] for r in run]
        tof = [r["tof_m"] for r in run if r["tof_m"] is not None]
        ranges = [r["range_m"] for r in run if r.get("range_m") is not None]
        errors = [abs(r["bearing_error"]) for r in run if r.get("bearing_error") is not None]
        out.update(rc_max=[max(abs(c[i]) for c in rc) for i in range(4)],
                   min_tof_m=min(tof) if tof else None,
                   range_m=None if not ranges else [round(min(ranges), 2), round(statistics.median(ranges), 2),
                                                    round(max(ranges), 2)],
                   bearing_error_deg=None if not errors else [round(statistics.median(errors), 1), round(max(errors), 1)],
                   travelled_m=run[-1].get("away"), height_cm=[min(r["height_cm"] for r in run),
                                                              max(r["height_cm"] for r in run)])
        headings = [abs(r["heading"]) for r in run if r.get("heading") is not None]
        if headings:                                    # degrees off the wall normal the approach handed over
            out.update(off_normal_deg=[round(statistics.median(headings), 1), round(max(headings), 1)],
                       floor_m=[min(r.get("floor", 0.) for r in run), max(r.get("floor", 0.) for r in run)])
        truth = [r["truth"] for r in run if "truth" in r]
        if truth:
            out["truth"] = dict(in_frame=round(sum(t["in_frame"] for t in truth)/len(truth), 3),
                                behind_rms_m=round(math.sqrt(statistics.fmean(t["behind_m"]**2 for t in truth)), 3),
                                heading_med_deg=round(statistics.median(abs(wrap(t["heading_deg"])) for t in truth), 1),
                                range_m=[round(min(t["range_m"] for t in truth), 2),
                                         round(max(t["range_m"] for t in truth), 2)])
    return out


def print_track_summary(summary, echo=print):
    if summary is None:
        echo("tracking: did not start")
        return
    echo(f"tracking: {summary['seconds']} s after a {summary['probe_s']} s probe; modes {summary['modes']}; "
         f"{summary['detections_per_s']} detections per second")
    echo(f"  {summary['probe']}")
    if "rc_max" in summary:
        echo(f"  largest rc (left/right, forward/back, up/down, yaw): {summary['rc_max']}; closest ToF {summary['min_tof_m']}; "
             f"estimated range min/median/max {summary['range_m']}; bearing error median/max {summary['bearing_error_deg']} deg")
    if "truth" in summary:
        echo(f"  test world: {summary['truth']}")


# -- simulation ------------------------------------------------------------------------------------
def simulate_episode(seed, plan, config=None, noise=None, log_dir=None, track=None, motion_name="side_slow",
                     response=None, track_seconds=20., probe=False, targets=1, close_m=None):
    """One stepsim.scenario approach, then the named objectpilot.tracksim target motion along the wall.

    targets: above 1 the approach is a tour (the scenario's print first, then others drawn from the
    wall, as in step_approach.simulate_episode) and the last print is the one that moves and is tracked."""
    import numpy as np
    from .stepsim import scenario
    from .tracksim import scenarios
    s = scenario(seed, (config or approach_config()).free_height)
    plan = replace(plan, label=s["label"])
    motion, seconds, wall = scenarios(np.random.default_rng(seed+7_000_000))[motion_name]
    if not wall:                                    # the print starts on the wall: it cannot move into it
        free = motion
        motion = lambda t: (min(0., free(t)[0]),)+free(t)[1:]
    x, y, _, heading = s["pose"]
    aircraft = SimTrackAircraft(seed+1_000_000, plan, noise, pose=(x, y, heading), prints=s["prints"],
                                response=response, motion=motion)
    aircraft.hold_m = (track or TrackConfig()).distance_m
    recorder = Recorder(log_dir, aircraft.clock, save_frames=False) if log_dir else MemoryRecorder(aircraft.clock)
    labels = [s["label"]]
    if targets > 1:
        import random
        labels += random.Random(seed+3_000_000).sample([p.label for p in s["prints"] if p.label != s["label"]], targets-1)
    flight = TrackFlight(aircraft, plan, recorder, config, clock=aircraft.clock, echo=lambda *a, **k: None,
                         track=track, track_seconds=min(track_seconds, seconds), probe=probe, targets=labels,
                         close_m=close_m)
    recorder.write(dict(event="start", mode="simulate", seed=seed, plan=asdict(plan), planner=asdict(flight.config),
                        motion=motion_name))
    outcome = flight.run(confirm=lambda text: True)
    recorder.close()
    rows = recorder.rows if isinstance(recorder, MemoryRecorder) else load_log(recorder.path)
    summary = track_summary(rows)
    row = dict(seed=seed, label=labels[-1], motion=motion_name, outcome=outcome, time_s=round(aircraft.world.time, 1),
               min_wall_m=round(aircraft.world.min_clearance, 3))
    if targets > 1:
        row.update(labels="+".join(labels), tour="+".join(o for _, o in flight.planner.results))
    if summary is not None and "truth" in summary:
        tw = aircraft.tracked
        row.update(in_frame=summary["truth"]["in_frame"], behind_rms_m=summary["truth"]["behind_rms_m"],
                   heading_med_deg=summary["truth"]["heading_med_deg"],
                   min_target_m=round(tw.min_target_m, 3), track_s=summary["seconds"],
                   lost_s=round(sum(v for k, v in summary["modes"].items() if k != "track")*TICK_S, 2),
                   height_m=[round(tw.z_low, 2), round(tw.z_high, 2)])
    return row, flight, recorder


def summarize_tracks(rows):
    tracked = [r for r in rows if "in_frame" in r]
    out = dict(episodes=len(rows), outcomes=dict(Counter(r["outcome"] for r in rows)), tracking_started=len(tracked))
    if any("tour" in r for r in rows):
        out["tours"] = dict(Counter(r.get("tour") for r in rows))
    if tracked:
        out.update(in_frame_median=round(statistics.median(r["in_frame"] for r in tracked), 3),
                   in_frame_worst=min(r["in_frame"] for r in tracked),
                   behind_rms_m_median=round(statistics.median(r["behind_rms_m"] for r in tracked), 3),
                   heading_med_deg_median=round(statistics.median(r["heading_med_deg"] for r in tracked), 1),
                   heading_med_deg_worst=max(r["heading_med_deg"] for r in tracked),
                   lost_s_median=statistics.median(r["lost_s"] for r in tracked),
                   closest_target_m=min(r["min_target_m"] for r in tracked),
                   closest_wall_m=min(r["min_wall_m"] for r in rows))
    return out


def motion_rows(seeds, out, plan, config, noise, name, keep=(), track=None, response=None, probe=False, targets=1):
    """The episodes of one target motion; the seeds in `keep` leave their flight log under `out`."""
    group = []
    for seed in seeds:
        log_dir = Path(out)/f"{name}-{seed}" if seed in keep else None
        row, _, recorder = simulate_episode(seed, plan, config, noise, log_dir, track, name, response, probe=probe,
                                            targets=targets)
        if log_dir:
            log = load_log(recorder.path)
            (log_dir/"summary.json").write_text(json.dumps(dict(flight_summary(log), tracking=track_summary(log)),
                                                           indent=1), encoding="utf-8")
        group.append(row)
    return group


def simulate(seeds, out, plan, config, noise, motions, keep_logs=3, track=None, response=None, echo=print,
             probe=False, targets=1):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=False)
    groups = {name: motion_rows(seeds, out, plan, config, noise, name, list(seeds)[:keep_logs], track, response, probe,
                                targets) for name in motions}
    return write_simulation(out, seeds, plan, track, groups, echo)


def write_simulation(out, seeds, plan, track, groups, echo=print):
    """groups: {motion: rows}. Writes episodes.csv and summary.json into `out`."""
    out = Path(out)
    table = {name: summarize_tracks(group) for name, group in groups.items()}
    rows = [row for group in groups.values() for row in group]
    fields = list(dict.fromkeys(k for r in rows for k in r))
    with open(out/"episodes.csv", "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    (out/"summary.json").write_text(json.dumps(dict(
        model="objectpilot.track_flight: the approach in objectpilot.stepsim, the tracking in objectpilot.tracksim "
              "(rc response estimated from the flights of December 3 and 7; not a flight model)",
        seeds=[seeds[0], seeds[-1]], plan=asdict(plan), track=asdict(track or TrackConfig()), results=table), indent=1),
        encoding="utf-8")
    echo(json.dumps(table, indent=1))
    return rows, table


# -- command line ----------------------------------------------------------------------------------
def track_options(parser):
    parser.add_argument("--track-m", type=float, default=TrackConfig().distance_m,
                        help="lens-to-target distance held while tracking (0.7-1.1 m)")
    parser.add_argument("--track-seconds", type=float, default=TRACK_SECONDS, help="tracking time before landing (10-120)")
    parser.add_argument("--track-follow", choices=("strafe", "yaw"), default="strafe",
                        help="strafe: slide sideways with the target; yaw: turn toward it and never move sideways")
    parser.add_argument("--track-speed", type=float, default=1.,
                        help="scale of the rc caps (0.5-1.3; none exceeds 40, the yaw 60); "
                             "1: forward 28, back 32, sideways 30, up/down 40, yaw 60")
    parser.add_argument("--track-latency", type=float, default=TrackConfig().latency_s,
                        help="age of a video frame when it reaches the detector, seconds (December 3 flight: 0.20-0.25)")
    parser.add_argument("--track-feed-forward", type=float, default=TrackConfig().feed_forward,
                        help="share of the target velocity added to the command (0-1)")
    parser.add_argument("--track-max-height-cm", type=float, default=None,
                        help="how high the aircraft may climb after the target while tracking (150-250; default: the "
                             "approach's --max-height-cm, 190). The ceiling and lamps must be 50 cm above it")
    parser.add_argument("--probe", action="store_true",
                        help="measure the rc response before tracking (26 s of small test moves, target still) "
                             "instead of using the response of this aircraft's three probes")
    parser.add_argument("--no-probe", action="store_true", help=argparse.SUPPRESS)      # the default since December 9


def track_config(a, error):
    if not (.7 <= a.track_m <= 1.1 and 10 <= a.track_seconds <= 120 and .5 <= a.track_speed <= 1.3
            and 0 <= a.track_latency <= .6 and 0 <= a.track_feed_forward <= 1):
        error("need 0.7 <= track-m <= 1.1, 10 <= track-seconds <= 120, 0.5 <= track-speed <= 1.3, "
              "0 <= track-latency <= 0.6 and 0 <= track-feed-forward <= 1")
    if a.track_max_height_cm is not None and not 150 <= a.track_max_height_cm <= 250:
        error("need 150 <= track-max-height-cm <= 250")
    base = TrackConfig()
    scale = lambda v: int(min(RC_LIMIT, round(v*a.track_speed)))
    return replace(base, distance_m=a.track_m, follow=a.track_follow, latency_s=a.track_latency,
                   feed_forward=a.track_feed_forward, max_yaw=int(min(RC_YAW_LIMIT, round(base.max_yaw*a.track_speed))),
                   max_forward=scale(base.max_forward), max_back=scale(base.max_back),
                   max_strafe=scale(base.max_strafe), max_vertical=scale(base.max_vertical))


def fly(argv, a, parser):
    """`step_approach fly` with its flight and aircraft replaced by the tracking ones."""
    from . import step_approach
    config = track_config(a, parser.error)
    if a.probe and a.no_probe:
        parser.error("--probe and --no-probe together")
    if not a.probe:
        config = flown_response(config)
    made = {}

    def flight(*args, **kwargs):
        made["flight"] = TrackFlight(*args, track=config, track_seconds=a.track_seconds, probe=a.probe,
                                     track_max_height_cm=a.track_max_height_cm, **kwargs)
        return made["flight"]
    original = step_approach.ApproachFlight, step_approach.TelloAircraft
    step_approach.ApproachFlight, step_approach.TelloAircraft = flight, TrackAircraft
    try:
        code = step_approach.main(["fly", *argv])
    finally:
        step_approach.ApproachFlight, step_approach.TelloAircraft = original
    log = Path(a.out)/"flight.jsonl"
    if log.exists():
        rows = load_log(log)
        summary = track_summary(rows)
        print_track_summary(summary)
        path = Path(a.out)/"summary.json"
        saved = json.loads(path.read_text(encoding="utf-8")) if path.exists() else flight_summary(rows)
        path.write_text(json.dumps(dict(saved, tracking=summary), indent=1), encoding="utf-8")
    return code


def main(argv=None):
    import sys
    from .stepsim import Noise, RESERVED_SEEDS
    from .tracksim import Response, scenarios
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv[:1] == ["fly"]:
        parser = argparse.ArgumentParser(prog="track_flight fly", add_help=False,
                                         description="FLY THE AIRCRAFT: step_approach fly, then tracking with rc")
        track_options(parser)
        parser.add_argument("--out")
        if "-h" in argv or "--help" in argv:
            parser.print_help()
            print("\nEvery option of `python -m objectpilot.step_approach fly` is accepted as well "
                  "(--free-height, --class-name, --weights, --far-weights, --listen, --guard-telemetry, ...).")
            return 0
        a, rest = parser.parse_known_args(argv[1:])
        if a.out is None:
            parser.error("--out is required")
        return fly(["--out", a.out, *rest], a, parser)
    parser = argparse.ArgumentParser(description="Approach, then continuous tracking (see research/TRACKING.md)")
    sub = parser.add_subparsers(dest="mode", required=True)
    sim = sub.add_parser("simulate", help="approach and tracking in the test worlds; no network")
    show = sub.add_parser("summary", help="summarize the tracking part of a flight.jsonl")
    sub.add_parser("fly", help="FLY THE AIRCRAFT (run `fly --help`)")
    sim.add_argument("--out", required=True)
    sim.add_argument("--episodes", type=int, default=30, help="seeds per target motion")
    sim.add_argument("--seed", type=int, default=60000)
    sim.add_argument("--free-height", action="store_true")
    sim.add_argument("--noise", help="JSON of stepsim Noise fields for the approach")
    sim.add_argument("--motions", nargs="+", default=["still", "side_slow", "side", "sway", "side_back", "bob",
                                                      "advance", "walk", "dart"])
    sim.add_argument("--response", help="JSON of tracksim Response fields (the rc response of the test world)")
    sim.add_argument("--keep-logs", type=int, default=2)
    sim.add_argument("--targets", type=int, default=1,
                     help="above 1: a tour of that many prints first (objectpilot.tour), then tracking of the last one")
    track_options(sim)
    show.add_argument("log")
    a = parser.parse_args(argv)
    if a.mode == "summary":
        rows = load_log(a.log)
        summary = track_summary(rows)
        print_track_summary(summary)
        return 0
    if Path(a.out).exists():
        parser.error(f"{a.out} already exists; logs are never overwritten, choose a new --out folder")
    import numpy as np
    known = scenarios(np.random.default_rng(0))
    if set(a.motions)-set(known):
        parser.error(f"unknown motions {sorted(set(a.motions)-set(known))}; choose from {sorted(known)}")
    seeds = list(range(a.seed, a.seed+a.episodes))
    if a.episodes < 1 or seeds[0] < RESERVED_SEEDS.stop and seeds[-1] >= RESERVED_SEEDS.start:
        parser.error("seeds 10000-59999 belong to the PID/PPO simulator splits; use 60000 or higher")
    config = approach_config()
    if a.free_height:
        from .step_approach import FREE_SEARCH
        config = replace(config, free_height=True, **FREE_SEARCH)
    plan = approach_plan(config)

    def fields_of(path, cls):
        fields = json.loads(Path(path).read_text(encoding="utf-8"))
        if set(fields)-set(cls.__dataclass_fields__):
            parser.error(f"unknown {cls.__name__} fields: {sorted(set(fields)-set(cls.__dataclass_fields__))}")
        return replace(cls(), **fields)
    noise = fields_of(a.noise, Noise) if a.noise else None
    response = fields_of(a.response, Response) if a.response else None
    if not 1 <= a.targets <= 3:
        parser.error("--targets is 1 to 3: the test world has three prints")
    simulate(seeds, a.out, plan, config, noise, a.motions, a.keep_logs, track_config(a, parser.error), response,
             probe=a.probe, targets=a.targets)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

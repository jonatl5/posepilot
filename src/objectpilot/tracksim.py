"""Test world for objectpilot.track: a moving print, an aircraft that answers rc, delayed video.

NOT a flight model. The aircraft's answer to `rc` is a guess at its form: every channel is a
first-order lag toward (units x speed per unit) after a command delay, with a small dead band
and a slow hover wander. The speeds, the delay and the lag are estimates from ONE flight
(December 3, runs/track-02; left/right was not measured in it); `Response` holds them so that
the controller can be run against other values (see `ROBUSTNESS`).

    python -m objectpilot.tracksim --episodes 20 --out runs/track-sim

Frame, as in objectpilot.stepsim: wall plane x = 0, aircraft at x < 0, y to the right when
facing the wall, z up, heading clockwise. The target is a flat print facing the aircraft; it
starts on the plane x = `target_x` and moves by `motion(t)`. With `wall=False` nothing is
behind it, so it can also move away.

Video: a frame is exposed every 1/30 s and reaches the detector `video_latency_s` later. The
detector takes the newest frame, needs `inference_s`, and starts on the next one.
"""
from collections import deque
from dataclasses import asdict, dataclass, replace
import argparse
import csv
import json
import math
from pathlib import Path
import statistics

import numpy as np

from .stepsim import Camera, Print
from .track import Probe, TrackConfig, TrackController, box_offset, clamp

TICK_S = .05


@dataclass
class Response:
    # December 3 flight (runs/track-02), one flight:
    yaw_dps_per_unit: float = .5     # a steady 25-unit turn
    move_ms_per_unit: float = .011   # forward/back, by the forward ToF and the box height
    strafe_ms_per_unit: float = .01  # not measured on December 3; the two December 7 probes read 0.012
    climb_ms_per_unit: float = .005  # 0.35-0.55 cm/s per unit
    lag_s: float = .45               # delay and lag together about 0.7 s on forward/back;
    command_delay_s: float = .25     # the split between the two is a fit
    wake_s: float = .8               # rc does nothing for this long after the first command that is not zero: the
                                     # first probe pulse turned 0%, 61% and 25% as far as the second in three flights
    deadband: int = 2                # rc units that do nothing (assumed)
    video_latency_s: float = .22     # 0.20-0.25 s against the state-stream yaw
    inference_s: float = .06         # 16.7 detections per second in the flight
    sheet: float = .08               # share of frames with a second, larger box around the print (the paper sheet
    sheet_scale: tuple = (1.3, 1.8)  # was boxed as a cup: 1.8 times as tall, confidence 0.3-0.7)
    state_period_s: float = .1
    state_age_s: float = .05
    tof_period_s: float = .2
    tof_age_s: float = .06
    drift_ms: float = .015           # hover wander, standard deviation of the velocity
    pixel_sd: float = .004
    size_sd: float = .02
    dropout: float = .04
    min_box_h: float = .08          # a smaller box is not detected (YOLO11s at 640: the cup print beyond about 3 m)
    tof_sd_m: float = .01
    floor: tuple = ()               # (y from, y to, height in m) of things on the floor: the state height is the
                                    # distance to what is under the aircraft (December 7, runs/track-05)


class TrackWorld:
    def __init__(self, rng, pose, target, motion=None, response=None, camera=None, wall=True, target_x=0.,
                 time=0.):
        self.rng, self.r, self.camera = rng, response or Response(), camera or Camera()
        self.x, self.y, self.z, self.heading = pose
        self.target, self.target_x, self.wall = target, target_x, wall
        self.hold_m = .9                 # set by the caller: the distance the tracker holds
        self.holder = (.5, .9)           # width and height of what carries the print and answers the forward ToF (assumed)
        self.motion = motion or (lambda t: (0., 0., 0.))
        self.time = self.t0 = time
        self.vf = self.vs = self.vz = self.wr = 0.
        self.wander = [0., 0.]
        self.rc_now, self.pending, self.first_rc = (0, 0, 0, 0), deque(), None
        self.frames, self.done, self.job, self.busy_until, self.last_frame = deque(maxlen=60), [], None, time, -1.
        self.next_frame = self.next_state = self.next_tof = time
        self.state, self.tof = None, None
        self.trace = []
        self.min_target_m = self.min_wall_m = math.inf
        self.z_low = self.z_high = self.z
        self.imu_bias = 0.
        self._sense()

    # -- truth ---------------------------------------------------------------------------
    @property
    def pose(self):
        return (self.x, self.y, self.z, self.heading)

    def target_at(self, t):
        dx, dy, dz = self.motion(t-self.t0)
        return self.target_x+dx, self.target.y+dy, self.target.z+dz

    def box(self):
        tx, ty, tz = self.target_at(self.time)
        shifted = Print(self.target.label, ty, tz, self.target.width, self.target.height)
        return self.camera.box((self.x-tx, self.y, self.z, self.heading), shifted)

    def truth(self):
        """Where the target is in the image and how far, without noise or delay."""
        tx, ty, tz = self.target_at(self.time)
        p = self.camera.project(self.pose, (tx, ty, tz))
        box = self.box()
        out = dict(t=round(self.time-self.t0, 3), range_m=round(math.hypot(tx-self.x, ty-self.y), 4),
                   target=(round(tx, 3), round(ty, 3), round(tz, 3)),
                   behind_m=round(math.hypot(tx-self.x-self.hold_m, ty-self.y), 4),   # from the place in front of the target
                   heading_deg=round(math.degrees(self.heading), 2), z=round(self.z, 3),
                   in_frame=bool(box is not None and box["visible"] >= .6))
        if p is not None:
            out["ex_deg"] = round(math.degrees(math.atan(2*(p[0]-.5)*math.tan(math.radians(self.camera.hfov_deg)/2))), 2)
            out["ey_deg"] = round(math.degrees(math.atan(2*(p[1]-.5)*math.tan(math.radians(self.camera.vfov_deg)/2))), 2)
        return out

    # -- sensors -------------------------------------------------------------------------
    def _tof(self):
        cos = math.cos(self.heading)
        if cos < .05:
            return None
        tx, ty, tz = self.target_at(self.time)
        reading = None
        ray = (tx-self.x)/cos
        hit_y = self.y+ray*math.sin(self.heading)
        if ray > 0 and abs(hit_y-ty) <= self.holder[0]/2 and abs(self.z-tz) <= self.holder[1]/2:
            reading = ray
        elif self.wall and -self.x > 0:
            reading = -self.x/cos
        if reading is None:
            return None
        reading += self.rng.normal(0, self.r.tof_sd_m)
        return None if reading > 1.22 else max(.03, reading)

    def _sense(self):
        r, t = self.r, self.time
        if t >= self.next_frame:
            self.next_frame += 1/30
            box, found = self.box(), []
            if box is not None and box["visible"] >= .6 and box["h"] >= r.min_box_h:
                if self.rng.random() >= r.dropout:
                    found.append((box["cx"]+self.rng.normal(0, r.pixel_sd), box["cy"]+self.rng.normal(0, r.pixel_sd),
                                  box["w"]*(1+self.rng.normal(0, r.size_sd)), box["h"]*(1+self.rng.normal(0, r.size_sd)),
                                  float(self.rng.uniform(.5, .95))))
                if self.rng.random() < r.sheet:
                    found.append((box["cx"]+self.rng.normal(0, .01), box["cy"]+self.rng.normal(0, .01),
                                  box["w"]*r.sheet_scale[0], box["h"]*r.sheet_scale[1], float(self.rng.uniform(.3, .7))))
            self.frames.append((t, found))
        if t >= self.next_state:
            self.next_state += r.state_period_s
            yaw = float(round((math.degrees(self.heading)+self.imu_bias+180) % 360-180))
            under = max((h for y0, y1, h in r.floor if y0 <= self.y <= y1), default=0.)
            self.state = (t, yaw, float(round((self.z-under)*100)))
        if t >= self.next_tof:
            self.next_tof += r.tof_period_s
            self.tof = (t, self._tof())
        # The detector: finish the frame it was working on, start on the newest one that has arrived.
        if t >= self.busy_until:
            if self.job is not None:
                self.done.append(self.job)
                self.job = None
            ready = [f for f in self.frames if f[0]+r.video_latency_s <= t and f[0] > self.last_frame]
            if ready:
                exposed, found = ready[-1]
                self.last_frame = exposed
                self.job = (exposed+r.video_latency_s, found)
                self.busy_until = t+r.inference_s

    # -- the aircraft's side -----------------------------------------------------------
    def rc(self, command):
        if self.first_rc is None and any(command):
            self.first_rc = self.time
        self.pending.append((self.time+self.r.command_delay_s, tuple(int(v) for v in command)))

    def advance(self, seconds, dt=.01):
        r = self.r
        for _ in range(max(1, round(seconds/dt))):
            while self.pending and self.pending[0][0] <= self.time:
                self.rc_now = self.pending.popleft()[1]
            awake = self.first_rc is not None and self.time >= self.first_rc+r.wake_s
            a, b, c, d = (0 if not awake or abs(v) <= r.deadband else v for v in self.rc_now)
            k = min(1., dt/r.lag_s)
            self.vf += (b*r.move_ms_per_unit-self.vf)*k
            self.vs += (a*r.strafe_ms_per_unit-self.vs)*k
            self.vz += (c*r.climb_ms_per_unit-self.vz)*k
            self.wr += (d*r.yaw_dps_per_unit-self.wr)*k
            for i in (0, 1):                               # slow wander of the hover (about 1 s)
                self.wander[i] += -self.wander[i]*dt+r.drift_ms*math.sqrt(2*dt)*self.rng.normal()
            self.heading += math.radians(self.wr)*dt
            cos, sin = math.cos(self.heading), math.sin(self.heading)
            self.x += (self.vf*cos-self.vs*sin+self.wander[0])*dt
            self.y += (self.vf*sin+self.vs*cos+self.wander[1])*dt
            self.z = max(.2, self.z+self.vz*dt)
            self.time += dt
            self._sense()
            tx, ty, tz = self.target_at(self.time)
            self.min_target_m = min(self.min_target_m, math.sqrt((tx-self.x)**2+(ty-self.y)**2+(tz-self.z)**2))
            if self.wall:
                self.min_wall_m = min(self.min_wall_m, -self.x)
            self.z_low, self.z_high = min(self.z_low, self.z), max(self.z_high, self.z)

    def read(self):
        """What the tracking loop sees now: state, forward ToF, and the detections finished since the last read."""
        r, t = self.r, self.time
        done, self.done = self.done, []
        state_t, yaw, h = self.state
        tof_t, tof = self.tof
        return dict(now=t, yaw=yaw, height_cm=h, state_age=round(t-state_t+r.state_age_s, 3), bat=80.,
                    tof=tof, tof_age=round(t-tof_t+r.tof_age_s, 3), detections=done)


# -- target motions ---------------------------------------------------------------------------
def still(t):
    return 0., 0., 0.


def ramp(axis, speed, distance, start=2.):
    """Move along one axis (0 away from the aircraft, 1 right, 2 up) at `speed` for `distance`, then stay."""
    def motion(t):
        out = [0., 0., 0.]
        out[axis] = math.copysign(clamp(abs(speed)*(t-start), 0., distance), speed)
        return tuple(out)
    return motion


def there_and_back(axis, speed, distance, start=2.):
    """Out by `distance`, back through the start to the other side, and back: a triangle wave."""
    def motion(t):
        travelled = max(0., abs(speed)*(t-start))
        phase = travelled % (4*distance)
        value = phase if phase < distance else 2*distance-phase if phase < 3*distance else phase-4*distance
        out = [0., 0., 0.]
        out[axis] = math.copysign(1., speed)*value
        return tuple(out)
    return motion


def sway(axis, amplitude, period, start=2.):
    """A smooth swing about the start: amplitude x sin."""
    def motion(t):
        out = [0., 0., 0.]
        out[axis] = amplitude*math.sin(2*math.pi*max(0., t-start)/period)
        return tuple(out)
    return motion


def walk(rng, speeds=(.12, .28, .10), start=2., seconds=40.):
    """A hand-held target: a new velocity every 1-2.5 s, with half a second to change over."""
    times, velocities, t = [start], [(0., 0., 0.)], start
    while t < start+seconds:
        t += float(rng.uniform(1., 2.5))
        times.append(t)
        velocities.append(tuple(float(rng.uniform(-s, s)) for s in speeds))
    grid = np.arange(0., start+seconds+1, .02)
    v = np.zeros((len(grid), 3))
    for k, tk in enumerate(times):
        v[grid >= tk] = velocities[k]
    kernel = np.ones(25)/25
    v = np.stack([np.convolve(v[:, i], kernel, mode="same") for i in range(3)], axis=1)
    path = np.cumsum(v, axis=0)*.02
    path[:, 0] = np.clip(path[:, 0], -.5, .6)
    path[:, 1] = np.clip(path[:, 1], -1.5, 1.5)
    path[:, 2] = np.clip(path[:, 2], -.35, .35)

    def motion(t):
        i = int(clamp(t/.02, 0, len(grid)-1))
        return tuple(float(x) for x in path[i])
    return motion


def scenarios(rng):
    """name -> (motion, seconds, wall behind the target)."""
    side = float(rng.choice((-1., 1.)))
    return dict(
        still=(still, 10., True),
        side_slow=(ramp(1, side*.15, 1.2), 14., True),
        side=(ramp(1, side*.30, 1.5), 12., True),
        side_back=(there_and_back(1, side*.25, .8), 18., True),
        sway=(sway(1, side*.40, 8.), 18., True),            # up to 0.31 m/s sideways
        bob=(sway(2, side*.20, 6.), 14., True),             # up to 0.21 m/s up and down
        advance=(ramp(0, -.25, .6), 10., True),            # toward the aircraft: it has to back away
        retreat=(there_and_back(0, .20, .8), 20., False),
        vertical=(there_and_back(2, side*.15, .3), 14., True),
        walk=(walk(rng), 25., False),
        dart=(ramp(1, side*.70, 1.0), 10., True),          # faster than the caps allow: lost, then found again
    )


def reactive(config):
    """The same controller without prediction: the newest box, no delay compensation, no feed-forward."""
    return replace(config, feed_forward=0., latency_s=0., lead_s=0., own_ahead=False)


# -- one episode ------------------------------------------------------------------------------
def run(seed, name, config=None, response=None, probe=False, keep_trace=False):
    rng = np.random.default_rng(seed)
    config = config or TrackConfig()
    motion, seconds, wall = scenarios(np.random.default_rng(seed+7_000_000))[name]
    target = Print(config.label, 0., float(rng.uniform(.9, 1.5)), .194, .188)
    distance = config.distance_m+float(rng.normal(0, .04))
    # The height it arrived at, not the one that centers the target: December 3 arrived with the
    # target 9 degrees above the image center.
    pose = (-distance, float(rng.normal(0, .04)),
            target.z+distance*math.tan(math.radians(config.tilt_deg))+float(clamp(rng.normal(0, .06), -.14, .14)),
            math.radians(float(rng.normal(0, 3))))
    world = TrackWorld(rng, pose, target, None, response, wall=wall)      # still until tracking begins
    first = world.read()
    measured = None
    # The wall normal as the approach hands it over: the state yaw that faces the wall (0 in this
    # world), found by the ToF sweep to within a few degrees (2 degrees assumed).
    normal = float(rng.normal(0, 2.))
    if probe:
        p, side, depth = Probe(normal_deg=normal if config.square else None), None, None
        while True:
            now = world.read()
            for _, boxes in now["detections"]:
                depth, side = box_offset(config, boxes[0])[:2] if boxes else (depth, side)
            command = p.step(now["now"], now["yaw"], now["height_cm"]/100, now["tof"], side, depth)
            if command is None:
                break
            world.rc(command)
            world.advance(TICK_S)
        world.rc((0, 0, 0, 0))
        if p.failed:
            return dict(seed=seed, scenario=name, outcome=f"rc_{p.why}: {p.failed}")
        config, measured = p.apply(config), dict(p.result)
        first = world.read()
    world.motion, world.t0, world.hold_m = motion, world.time, config.distance_m
    controller = TrackController(config, first["now"], first["yaw"], first["height_cm"]/100,
                                 normal if config.square else None)     # square=False: as flown, without the normal
    rows, outcome = [], "completed"
    while world.time-world.t0 < seconds:
        now = world.read()
        for received_at, boxes in now["detections"]:
            controller.detect(received_at, boxes)
        command, info = controller.step(now["now"], now["yaw"], now["height_cm"]/100, now["tof"], now["tof_age"])
        if info["mode"] == "hover" and info["age"] is not None and info["age"] > config.lost_s:
            outcome = "target_lost"
            break
        world.rc(command)
        truth = world.truth()
        rows.append(dict(truth, rc=command, mode=info["mode"], est_range=info.get("range_m")))
        world.advance(TICK_S)
    moving = [r for r in rows if r["t"] >= 2.]
    seen = [r for r in moving if "ex_deg" in r and r["in_frame"]]
    framing = rows[0].get("ey_deg", 0.) if config.hold_framing else 0.     # the vertical place that is held

    def flips(channel):                 # reversals of one rc channel per second (5 units or less count as zero)
        signs = [math.copysign(1, r["rc"][channel]) for r in rows if abs(r["rc"][channel]) > 5]
        return sum(a != b for a, b in zip(signs, signs[1:]))/max(1e-9, len(rows)*TICK_S)
    lost_ticks = sum(r["mode"] != "track" for r in moving)
    out = dict(seed=seed, scenario=name, outcome=outcome,
               in_frame=round(sum(r["in_frame"] for r in moving)/max(1, len(moving)), 4),
               bearing_rms_deg=round(math.sqrt(statistics.fmean(r["ex_deg"]**2 for r in seen)), 2) if seen else None,
               bearing_max_deg=round(max(abs(r["ex_deg"]) for r in seen), 2) if seen else None,
               vertical_rms_deg=round(math.sqrt(statistics.fmean((r["ey_deg"]-framing)**2 for r in seen)), 2) if seen else None,
               climbed_m=round(max(abs(r["z"]-rows[0]["z"]-(r["target"][2]-rows[0]["target"][2])) for r in rows), 3),
               range_rms_m=round(math.sqrt(statistics.fmean((r["range_m"]-config.distance_m)**2 for r in moving)), 3),
               behind_rms_m=round(math.sqrt(statistics.fmean(r["behind_m"]**2 for r in moving)), 3),
               heading_max_deg=round(max(abs(r["heading_deg"]) for r in moving), 1),
               heading_med_deg=round(statistics.median(abs(r["heading_deg"]) for r in moving), 1),   # off the wall normal
               flips_per_s=round(max(flips(0), flips(3)), 2),      # left/right and yaw, the twitchy ones on December 3
               range_min_m=round(min(r["range_m"] for r in rows), 3),
               lost_s=round(lost_ticks*TICK_S, 2), min_target_m=round(world.min_target_m, 3),
               min_wall_m=None if not wall else round(world.min_wall_m, 3),
               final_range_m=rows[-1]["range_m"], final_ex_deg=rows[-1].get("ex_deg"))
    if measured is not None:
        out["probe"] = measured
    if keep_trace:
        out["trace"] = rows
    return out


def summarize(rows):
    """Per scenario: medians over the seeds, and the worst cases that matter for safety."""
    out = {}
    for name in dict.fromkeys(r["scenario"] for r in rows):
        group = [r for r in rows if r["scenario"] == name]
        ok = [r for r in group if r.get("in_frame") is not None]

        def median(key):
            values = [r[key] for r in ok if r.get(key) is not None]
            return None if not values else round(statistics.median(values), 3)
        out[name] = dict(episodes=len(group), lost=sum(r["outcome"] == "target_lost" for r in group),
                         in_frame=median("in_frame"), bearing_rms_deg=median("bearing_rms_deg"),
                         vertical_rms_deg=median("vertical_rms_deg"), range_rms_m=median("range_rms_m"),
                         behind_rms_m=median("behind_rms_m"), heading_max_deg=median("heading_max_deg"),
                         heading_med_deg=median("heading_med_deg"), climbed_m=median("climbed_m"),
                         lost_s=median("lost_s"), flips_per_s=median("flips_per_s"),
                         closest_target_m=min((r["min_target_m"] for r in ok), default=None),
                         closest_wall_m=min((r["min_wall_m"] for r in ok if r["min_wall_m"] is not None), default=None))
    return out


def _speeds(factor):
    base = Response()
    return {f: round(getattr(base, f)*factor, 5)
            for f in ("yaw_dps_per_unit", "move_ms_per_unit", "strafe_ms_per_unit", "climb_ms_per_unit")}


# Worlds that differ from the one-flight estimate in `Response`.
ROBUSTNESS = dict(
    nominal={},
    half_speed=_speeds(.5),
    double_speed=_speeds(2.),
    slow_strafe=dict(strafe_ms_per_unit=.005),      # the channel that was not measured
    fast_strafe=dict(strafe_ms_per_unit=.02),
    slow_lag=dict(lag_s=.80, command_delay_s=.40),
    fast_lag=dict(lag_s=.25, command_delay_s=.10),
    late_video=dict(video_latency_s=.40),
    early_video=dict(video_latency_s=.10),
    slow_detector=dict(inference_s=.20),
    wide_deadband=dict(deadband=6),
    noisy=dict(pixel_sd=.008, size_sd=.05, dropout=.15, drift_ms=.03),
    sheet_often=dict(sheet=.35),
    floor_things=dict(floor=((.3, .8, .6), (-.8, -.3, .6))),     # 60 cm high, 50 cm wide, on both sides of the start
)


def jobs(config):
    """Every batch of the comparison: (key, controller, config, Response fields, probe first)."""
    # As flown on December 7: the heading left by the probe is the frame, the yaw points at the
    # target, the height reading is the height.
    flown, floor = replace(config, square=False, height_jump_m=9., height_slack_ms=99.), ROBUSTNESS["floor_things"]
    out = [(label, label, cfg, fields, probe) for label, cfg, fields, probe in (
        ("predict", config, {}, False), ("predict_probed", config, {}, True), ("react", reactive(config), {}, False),
        ("predict_yaw", replace(config, follow="yaw"), {}, False),
        ("react_yaw", reactive(replace(config, follow="yaw")), {}, False),
        ("flown_dec7", flown, {}, True), ("flown_dec7_floor", flown, floor, True), ("predict_probed_floor", config, floor, True))]
    for label, fields in ROBUSTNESS.items():
        for probe in (False, True):
            out.append((f"robustness:{label}{'+probe' if probe else ''}", "predict_probed" if probe else "predict",
                        config, fields, probe))
    return out


def job_rows(job, seeds):
    """All scenarios x seeds of one batch."""
    key, controller, cfg, fields, probe = job
    response = next(name for name, values in ROBUSTNESS.items() if values == fields)
    return [dict(run(seed, name, cfg, replace(Response(), **fields), probe=probe), controller=controller, response=response)
            for name in scenarios(np.random.default_rng(0)) for seed in seeds]


def write(out, config, seeds, results):
    """results: {job key: rows}. Writes episodes.csv and summary.json; returns the summary."""
    table, robust, every = {}, {}, []
    for key, rows in results.items():
        every += rows
        if not key.startswith("robustness:"):
            table[key] = summarize(rows)
            continue
        ok = [r for r in rows if r.get("in_frame") is not None]
        robust[key.split(":")[1]] = dict(
            in_frame=round(statistics.fmean(r["in_frame"] for r in ok), 4),
            lost=sum(r["outcome"] == "target_lost" for r in rows),
            stopped_by_probe=sum(r["outcome"].startswith("rc_") for r in rows),
            range_rms_m=round(statistics.median(r["range_rms_m"] for r in ok), 3),
            bearing_rms_deg=round(statistics.median(r["bearing_rms_deg"] for r in ok if r["bearing_rms_deg"] is not None), 2),
            flips_per_s=round(statistics.median(r["flips_per_s"] for r in ok), 2),
            heading_med_deg=round(statistics.median(r["heading_med_deg"] for r in ok), 1),
            climbed_max_m=max(r["climbed_m"] for r in ok),
            closest_target_m=min(r["min_target_m"] for r in ok),
            closest_wall_m=min(r["min_wall_m"] for r in ok if r["min_wall_m"] is not None))
    fields = list(dict.fromkeys(k for r in every for k in r if k not in ("probe", "trace")))
    with open(out/"episodes.csv", "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(every)
    summary = dict(model="objectpilot.track in objectpilot.tracksim; the rc response is an estimate from the flights "
                         "of December 3 and 7 (runs/track-02, track-04, track-05)",
                   seeds=[seeds[0], seeds[-1]], config=asdict(config), response=asdict(Response()),
                   scenarios=table, robustness=robust)
    (out/"summary.json").write_text(json.dumps(summary, indent=1), encoding="utf-8")
    return summary


def main(argv=None):
    parser = argparse.ArgumentParser(description="objectpilot.track in the tracking test world (not a flight model)")
    parser.add_argument("--out", required=True)
    parser.add_argument("--episodes", type=int, default=20, help="seeds per scenario")
    parser.add_argument("--seed", type=int, default=70000)
    parser.add_argument("--distance-m", type=float, default=TrackConfig().distance_m)
    a = parser.parse_args(argv)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=False)
    config = replace(TrackConfig(), distance_m=a.distance_m)
    seeds = range(a.seed, a.seed+a.episodes)
    summary = write(out, config, seeds, {job[0]: job_rows(job, seeds) for job in jobs(config)})
    print(json.dumps(dict(scenarios=summary["scenarios"], robustness=summary["robustness"]), indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

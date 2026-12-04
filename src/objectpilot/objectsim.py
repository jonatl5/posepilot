"""Geometric test world for the object approach. NOT a validated flight model.

`stepsim.StepWorld` with the wall prints replaced by upright objects on supports (a table,
a stool) or on the floor. What differs from the print world, and what is assumed:

- **Box.** The object is a cylinder; its box is the bounding box of the projected top and
  bottom rims, so seen from above it is taller than its height alone.
- **Detection** falls with the box height in the frame: none under 0.065, full from 0.085
  (the cup print in flight: found at 0.085, lost at 0.075), and none beyond 3.6 m. Real
  objects have not been screened on the stream; this is the print's curve.
- **Forward ToF.** The beam is taken as a 25 degree square. An object returns its own range
  only if it fills at least `tof_cover` of the beam (0.06: a cup out to about 0.9 m, a
  bottle to about 1.1 m); otherwise the reading is the wall behind it, or nothing beyond
  1.22 m. Unmeasured for small objects: the first object flights log it.
- **Downward ToF.** Over a support the height reading drops by the support's height.

World frame: the target stands at the origin, the aircraft starts at x < 0 and heading 0
looks along +x. Supports extend behind the object; an optional wall stands at x = wall_x.
"""
from dataclasses import dataclass, replace
import math

import numpy as np

from .objectwise import ObjectConfig, ObjectPlanner, fit_height, stop_range
from .stepsim import StepWorld
from .stepwise import summarize

CATALOG = {"cup": (.085, .10), "bottle": (.07, .22), "teddy bear": (.22, .28), "backpack": (.30, .45)}  # width, height
SMALL = ("cup",)                 # start within 1.7 m: the box is under the detection size farther away
BEAM_DEG = 12.5                  # half-width of the forward ToF beam
TOF_MAX_M = 1.22


@dataclass
class Thing:
    label: str
    x: float
    y: float
    z: float                     # base: the top of its support, or 0 on the floor
    width: float
    height: float


@dataclass
class Support:
    x0: float
    x1: float
    y0: float
    y1: float
    top: float


class ObjectWorld(StepWorld):
    def __init__(self, rng, pose, things, supports=(), wall_x=None, camera=None, noise=None, frames=6,
                 speed_cm_s=30, tof_cover=.06):
        super().__init__(rng, pose, things, camera, noise, frames, speed_cm_s)
        self.supports, self.wall_x, self.tof_cover = list(supports), wall_x, tof_cover
        self.min_object_m, self.over_support = math.inf, False
        self._track()

    # -- geometry ---------------------------------------------------------------
    def thing_box(self, thing):
        """Clipped box of the cylinder's two rims: dict(cx, cy, w, h, full_h, visible, depth) or None."""
        rim = [(thing.x+thing.width/2*math.cos(a), thing.y+thing.width/2*math.sin(a), z)
               for a in np.linspace(0, 2*math.pi, 12, endpoint=False) for z in (thing.z, thing.z+thing.height)]
        points = [self.camera.project(self.pose, p) for p in rim]
        if any(p is None for p in points):
            return None
        u0, u1 = min(p[0] for p in points), max(p[0] for p in points)
        v0, v1 = min(p[1] for p in points), max(p[1] for p in points)
        cu0, cu1, cv0, cv1 = max(u0, 0.), min(u1, 1.), max(v0, 0.), min(v1, 1.)
        if cu1 <= cu0 or cv1 <= cv0:
            return None
        return dict(cx=(cu0+cu1)/2, cy=(cv0+cv1)/2, w=cu1-cu0, h=cv1-cv0, full_h=v1-v0,
                    visible=(cu1-cu0)*(cv1-cv0)/((u1-u0)*(v1-v0)), depth=sum(p[2] for p in points)/len(points))

    def relative(self, thing):
        """(forward, right) of the thing's axis from the lens, in metres."""
        rx, ry = thing.x-self.x, thing.y-self.y
        return (rx*math.cos(self.heading)+ry*math.sin(self.heading),
                -rx*math.sin(self.heading)+ry*math.cos(self.heading))

    def surface_m(self):
        """Height of whatever is under the aircraft: a support's top, or the floor."""
        return max([s.top for s in self.supports if s.x0 <= self.x <= s.x1 and s.y0 <= self.y <= s.y1],
                   default=0.)

    def _track(self):
        for thing in self.prints:
            self.min_object_m = min(self.min_object_m, math.hypot(thing.x-self.x, thing.y-self.y)-thing.width/2)
        self.over_support = self.over_support or (self.z > .1 and self.surface_m() > 0)

    def tof_range(self):
        """Noise-free forward ToF reading: the nearest object filling enough of the beam, else the wall."""
        best = None
        for thing in self.prints:
            forward, right = self.relative(thing)
            if forward <= .05:
                continue
            side = math.degrees(math.atan2(right, forward))
            half = math.degrees(math.atan(thing.width/2/forward))
            low = math.degrees(math.atan((thing.z-self.z)/forward))
            high = math.degrees(math.atan((thing.z+thing.height-self.z)/forward))
            wide = max(0., min(side+half, BEAM_DEG)-max(side-half, -BEAM_DEG))
            tall = max(0., min(high, BEAM_DEG)-max(low, -BEAM_DEG))
            if wide*tall/(2*BEAM_DEG)**2 >= self.tof_cover:
                reading = math.hypot(forward, right)-thing.width/2
                best = reading if best is None else min(best, reading)
        cos = math.cos(self.heading)
        if self.wall_x is not None and cos > .05:
            wall = (self.wall_x-self.x)/cos
            best = wall if best is None else min(best, wall)
        return best

    # -- StepWorld interface ----------------------------------------------------
    def detect_probability(self, thing, box):
        p_size = float(np.interp(box["full_h"], [.065, .085], [0., .97]))
        p_range = float(np.interp(box["depth"], [2.8, 3.6], [1., 0.]))
        p_cut = 1. if box["visible"] >= .85 else .7 if box["visible"] >= .6 else 0.
        return p_size*p_range*p_cut*self.n.detect_scale

    def observe(self):
        r, n = self.rng, self.n
        frames = []
        for _ in range(self.frames):
            detections = []
            for thing in self.prints:
                box = self.thing_box(thing)
                if box is None or r.random() >= self.detect_probability(thing, box):
                    continue
                confidence = float(np.interp(box["full_h"], [.07, .12], [.35, .9]))
                detections.append((thing.label, box["cx"]+r.normal(0, n.pixel_sd), box["cy"]+r.normal(0, n.pixel_sd),
                                   box["w"]*(1+r.normal(0, n.size_sd)), box["h"]*(1+r.normal(0, n.size_sd)),
                                   confidence))
            frames.append(detections)
        true = self.tof_range()
        shared = r.normal(0, n.tof_obs_sd_m) if n.tof_obs_sd_m else 0.
        replies = []
        for _ in range(self.frames):
            reading = None
            if true is not None:
                reading = true+n.tof_bias_m+shared+r.normal(0, n.tof_sd_m+.002*true)
                if reading > TOF_MAX_M or r.random() < n.tof_dropout:
                    reading = None
            replies.append(reading)
        self.time += .6
        self._drift()
        return frames, replies

    def _drift(self):
        super()._drift()
        self._track()

    def execute(self, command):
        reply = super().execute(command)
        self._track()
        return reply


def scenario(seed, floor_share=.15, neighbour_m=(.75, 1.05)):
    """One object on a support (or the floor), a second one of another class beside it, and a start.

    neighbour_m: how far to the side the second object's middle stands (at least 0.5 m of free
    space between the two). The planner sees only its target: a nearer neighbour can end up
    beside the flight path of an oblique start.
    """
    r = np.random.default_rng(seed)
    labels = list(CATALOG)
    label = labels[int(r.integers(len(labels)))]
    scale = float(r.uniform(.75, 1.30))                     # this object against the class height
    width, height = CATALOG[label][0]*scale, CATALOG[label][1]*scale
    top = 0. if r.random() < floor_share else float(r.uniform(.45, 1.10))
    target = Thing(label, 0., 0., top, width, height)
    other = labels[(labels.index(label)+1+int(r.integers(len(labels)-1))) % len(labels)]
    side = float(r.choice([-1., 1.])*r.uniform(*neighbour_m))
    things = [target, Thing(other, float(r.uniform(-.05, .15)), side, top, *CATALOG[other])]
    edge = float(r.uniform(.05, .20))                       # the object's front stands this far behind the edge
    supports = [Support(-(edge+width/2), .70, -1.1, 1.1, top)] if top else []
    wall_x = None if r.random() < .3 else float(r.uniform(.35, 1.5))
    distance = float(r.uniform(1.2, 1.7) if label in SMALL else r.uniform(1.5, 2.6))
    view = math.radians(float(r.uniform(-35, 35)))           # in front of the support
    x, y = -distance*math.cos(view), -distance*math.sin(view)
    offset = math.radians(float(r.uniform(-180, 180) if r.random() < .4 else r.uniform(-25, 25)))
    return dict(seed=seed, label=label, target=target, things=things, supports=supports, wall_x=wall_x,
                distance_m=distance, view_deg=math.degrees(view), heading_offset_deg=math.degrees(offset),
                size_scale=scale, pose=(x, y, 0., math.atan2(-y, -x)+offset))


def true_goal_m(world, target, config):
    """(range to stop at, True if a height limit set the flight height): the planner's rule with the truth.

    Ranges are to the object's front, where the cylinder's outline and the forward ToF both are.
    """
    tan_half_v = math.tan(math.radians(world.camera.vfov_deg)/2)
    box = world.thing_box(target)
    front = math.hypot(target.x-world.x, target.y-world.y)-target.width/2
    plain = stop_range(front, box["full_h"] if box else target.height/(2*tan_half_v)/front, config)
    z = target.z+target.height/2
    lens = z+plain*math.tan(math.radians(config.tilt_deg))
    return (fit_height(plain, z, target.z, target.z+target.height, config, tan_half_v)[0],
            not config.min_height_cm/100 <= lens <= config.max_height_cm/100)


def final_metrics(world, target, outcome, config, z=None):
    """True final pose against the object, and the success rule of every object result table.

    z: the hover height when the world has already landed.
    """
    landed, world.z = world.z, world.z if z is None else z
    tan_half_v = math.tan(math.radians(world.camera.vfov_deg)/2)
    distance = math.hypot(target.x-world.x, target.y-world.y)
    front = distance-target.width/2
    bearing = math.degrees(math.atan2(target.y-world.y, target.x-world.x)-world.heading)
    bearing = (bearing+180) % 360-180
    goal, limited = true_goal_m(world, target, config)
    below = math.atan2(world.z-(target.z+target.height/2), distance)-math.radians(world.camera.tilt_deg)
    ey = math.tan(below)/(2*tan_half_v)
    box = world.thing_box(target)
    in_frame = box is not None and box["visible"] > .97
    far = goal > config.stand_off_m+.01                 # a large or a low object: the goal is itself an estimate
    metrics = dict(range_m=round(front, 3), goal_m=round(goal, 3), range_error_m=round(front-goal, 3),
                   bearing_deg=round(bearing, 1), image_row=round(ey, 3), in_frame=in_frame,
                   final_height_m=round(world.z, 3), min_object_m=round(world.min_object_m, 3),
                   over_support=world.over_support, object_height_m=round(target.height, 3),
                   support_m=round(target.z, 3))
    # Arrived within 12 cm of the goal (15% for a goal beyond the stand-off), facing the object, the
    # object on the image center (inside the frame where a height limit binds), never nearer than
    # 35 cm and never over the table.
    metrics["success"] = bool(outcome == "arrived" and abs(front-goal) <= (max(.12, .15*goal) if far else .12)
                              and abs(bearing) <= 6 and (in_frame if limited else abs(ey) <= .15)
                              and world.min_object_m >= .35 and not world.over_support)
    world.z = landed
    return metrics


def run_episode(seed, config=None, noise=None, tof_cover=.06, keep_log=False, **scene):
    """The planner alone in the test world (objectpilot.object_approach runs the full flight loop)."""
    s = scenario(seed, **scene)
    config = config or ObjectConfig()
    config = replace(config, label=s["label"])
    x, y, _, heading = s["pose"]
    world = ObjectWorld(np.random.default_rng(seed+1_000_000), (x, y, config.search_heights_cm[0]/100, heading),
                        s["things"], s["supports"], s["wall_x"], noise=noise, tof_cover=tof_cover)
    planner = ObjectPlanner(config)
    log = []
    while True:
        frames, replies = world.observe()
        obs = summarize(frames, replies, s["label"], yaw_deg=world.imu_yaw(),
                        height_cm=float(round((world.z-world.surface_m())*100)))
        decision = planner.decide(obs)
        reply = None
        if decision.command and not decision.outcome:
            reply = world.execute(decision.command)
            planner.applied(decision.command, reply)
        if keep_log:
            log.append(dict(t=round(world.time, 1), phase=decision.phase, reason=decision.reason,
                            command=decision.command, reply=reply,
                            box=None if obs.box is None else [round(v, 3) for v in obs.box],
                            tof=None if obs.tof is None else round(obs.tof, 3),
                            range=None if planner.range_m is None else round(planner.range_m, 3),
                            box_range=None if planner.box_range_m is None else round(planner.box_range_m, 3),
                            goal=None if planner.goal_m is None else round(planner.goal_m, 3),
                            k=round(planner.size.k, 4), sd=round(planner.size.sd, 3),
                            x=round(world.x, 3), y=round(world.y, 3), z=round(world.z, 3),
                            heading_deg=round(math.degrees(world.heading), 1)))
        if decision.outcome:
            break
    result = dict(seed=seed, label=s["label"], start_distance_m=round(s["distance_m"], 3),
                  start_view_deg=round(s["view_deg"], 1), size_scale=round(s["size_scale"], 2),
                  outcome=planner.outcome, commands=planner.commands, observations=planner.observations,
                  time_s=round(world.time, 1), size=planner.size.report(),
                  **final_metrics(world, s["target"], planner.outcome, config))
    return (result, log) if keep_log else result


def summarize_results(rows):
    def median(values):
        values = sorted(values)
        return round(values[len(values)//2], 3) if values else None
    arrived = [r for r in rows if r["outcome"] == "arrived"]
    outcomes, by_label = {}, {}
    for r in rows:
        outcomes[r["outcome"]] = outcomes.get(r["outcome"], 0)+1
        by_label.setdefault(r["label"], []).append(r["success"])
    return dict(episodes=len(rows), success=round(sum(r["success"] for r in rows)/len(rows), 3), outcomes=outcomes,
                success_by_label={k: round(sum(v)/len(v), 3) for k, v in sorted(by_label.items())},
                success_on_floor=(round(sum(r["success"] for r in rows if not r["support_m"])
                                        / max(1, sum(not r["support_m"] for r in rows)), 3)),
                arrived_median_abs_range_error_m=median(abs(r["range_error_m"]) for r in arrived),
                arrived_max_abs_range_error_m=max((abs(r["range_error_m"]) for r in arrived), default=None),
                arrived_median_abs_image_row=median(abs(r["image_row"]) for r in arrived),
                closest_to_an_object_m=min(r["min_object_m"] for r in rows),
                closer_than_35_cm=sum(r["min_object_m"] < .35 for r in rows),
                over_a_support=sum(r["over_support"] for r in rows),
                median_commands=median(r["commands"] for r in rows), median_time_s=median(r["time_s"] for r in rows))

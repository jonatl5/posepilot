"""Several prints in one flight: remember where each one is before the first approach.

`TourPlanner` wraps one `StepPlanner` per target and has the same `decide` / `applied`
interface, except that `decide` takes one `StepObservation` per label.

1. Survey. From the start spot the search pattern of the first target's planner runs with the
   targets hidden from it, until every target has been seen. Each sighting keeps the bearing
   (IMU heading plus the box offset), the box and the lens height.
2. Approach. A fresh planner flies to the first target as in a one-target flight.
3. Crossing. At arrival the aircraft is square to the wall, and the ToF sweep has given the wall
   normal. With the two bearings from the start spot and the range of the first print there
   (its box height then, against box height x ToF measured on the way in), the second print lies
   `perp x (tan b - tan a)` along the wall, and its height follows from its box row. The aircraft
   backs off to `transit_m`, takes the height, strafes that distance and hands over to a fresh
   planner. It neither returns to the start nor turns to search.

4. Look. If the next print was not seen in the survey, the first approach did not end square, or
   the crossing ended without the print in view, the aircraft backs straight off to `retreat_m`
   and looks 30 and 60 degrees to the left and right from there, on each height level. The wall
   is in front, so it never turns round; and the planner's own search is kept away from the
   wall, where it would step toward a weak sighting without a ToF range. A print seen more than
   20 degrees off the wall normal is not approached on that slant (the forward ToF reads long
   there): the aircraft turns square again and strafes in front of it first.

Close-in (`close_m`, the first print only): the print's planner stops `close_m + 0.50` from the
wall, and from there the aircraft steps forward by the forward ToF alone to `close_m`, then backs
away after two looks (about 1.7 s). The print is cut by every image edge that close, so the detector has no
part in it. SDK moves are at least 20 cm and scatter by about 11% of their length (November 13),
so the distance is reached in two steps with the last one near 20 cm; that step is sized from
two looks, the shorter reading counting; and a hover 8 to 17 cm short of the goal, where no
20 cm step fits, backs off 20 cm and steps once more. One step of 35 cm from the usual stand-off
ended between 8 and 31 cm from the wall in simulation, once 5 cm.

Assumptions: the targets hang on one flat wall, and the strip of wall between them is clear at
`transit_m`. Not flown; see research/STEP_APPROACH.md, "Two prints in one flight".
"""
from dataclasses import asdict, dataclass, replace
import math
import statistics

from .stepwise import Decision, StepPlanner, check_command


def wrap(degrees):
    return (degrees+180) % 360-180


@dataclass
class Sighting:
    """One target as seen from the start spot."""
    label: str
    bearing: float              # degrees clockwise, in the tour's heading frame
    ex_deg: float               # box center right of the image center
    cy: float                   # box center down the frame
    box_h: float
    height_cm: float | None     # lens height at the look
    conf: float
    seen: float                 # share of the frames
    weak: bool = False          # in under half of the frames, or cut by the left or right edge


def crossing(first, second, normal_deg, first_range_m, tilt_deg, tan_half_v):
    """The second print relative to the first, from two sightings made at one spot.

    normal_deg: heading that faces the wall squarely, in the frame of the bearings.
    first_range_m: horizontal distance from that spot to the first print.
    Returns (metres to the right along the wall, height of the second print's center in cm or
    None, perpendicular distance of the spot from the wall), or None when a print was seen
    more than 70 degrees off the normal: the tangent is useless there.
    """
    a, b = (math.radians(wrap(s.bearing-normal_deg)) for s in (first, second))
    if max(abs(a), abs(b)) > math.radians(70):
        return None
    perp = first_range_m*math.cos(a)
    height = None
    if second.height_cm is not None:
        depth = perp/math.cos(b)*math.cos(math.radians(second.ex_deg))      # along the optical axis
        below = math.atan(2*(second.cy-.5)*tan_half_v)
        height = second.height_cm-100*depth*math.tan(math.radians(tilt_deg)+below)
    return perp*(math.tan(b)-math.tan(a)), height, perp


class TourPlanner:
    def __init__(self, config, labels, transit_m=1., pause_observations=2, survey_extra_views=4, retreat_m=2.,
                 close_m=None, close_count=1, close_tol_m=.05, close_floor_m=.07, close_redo_m=.08, close_hold=0,
                 last_config=None):
        """labels: the targets in visiting order. transit_m: distance from the wall while crossing
        (inside ToF range, outside the planner's strafe clearance). survey_extra_views: views the
        survey still takes for the other targets once the first one has been seen. retreat_m:
        distance from the wall for the look to both sides when there is no map to the next print.
        close_m: lens-to-wall distance for the first close_count prints, after the arrival at the
        stand-off (None: stay at the stand-off). Under close_m - close_tol_m the tour backs off;
        the flight layer may abort under close_m - close_floor_m (near_floor_m).
        last_config: the planner settings for the last target, where they differ from the others'
        (objectpilot.track_flight ends that approach at the tracking distance)."""
        if len(labels) < 2 or len(set(labels)) != len(labels):
            raise ValueError("a tour needs two or more different labels")
        self.c, self.labels, self.last_config = config, list(labels), last_config
        self.transit_m, self.pause_observations, self.retreat_m = transit_m, pause_observations, retreat_m
        self.survey_extra_views, self.views_since_first = survey_extra_views, 0
        self.tan_half = math.tan(math.radians(config.hfov_deg)/2)
        self.tan_half_v = math.tan(math.radians(config.vfov_deg)/2)
        self.heading, self.last_yaw = 0., None
        self.stage = "survey"
        self.close_m, self.close_count, self.close_tol_m, self.close_floor_m = close_m, close_count, close_tol_m, close_floor_m
        self.close, self.leaving, self.left_cm = None, False, 0
        self.close_redo_m, self.close_hold = close_redo_m, close_hold
        self.inner = self._planner(self.labels[0])      # its search pattern is the survey
        self.sightings, self.results, self.events = {}, [], []
        self.queue = []                 # the tour's own (command, reason) pairs
        self.own_commands = self.finished_commands = self.retries = self.pause = 0
        self.from_inner, self.last_reason = False, None
        self.first_level_done = False
        self.k_samples, self.transit, self.look, self.looked = [], None, None, False
        self.outcome = None

    # -- what the flight loop reads ----------------------------------------------
    @property
    def label(self):
        return self.inner.c.label

    @property
    def commands(self):
        return self.own_commands+self.finished_commands+self.inner.commands

    @property
    def phase(self):
        return self.stage if self.stage != "approach" else self.inner.phase

    def _own(self):
        return self.stage if self.stage in ("transit", "look", "close") else "tour"

    @property
    def near_floor_m(self):
        """Forward range the flight layer should allow right now, or None for its usual limit: lower
        while the aircraft closes in on a print and until it has backed away again."""
        return self.close_m-self.close_floor_m if self.stage == "close" or self.leaving else None

    @property
    def squared(self):
        return self.inner.squared

    def take_events(self):
        events, self.events = self.events, []
        return events

    # -- outputs -------------------------------------------------------------------
    def _issue(self, command, reason):
        check_command(command)
        self.own_commands += 1
        self.from_inner, self.last_reason = False, reason
        return Decision(command, self._own(), reason)

    def _wait(self, reason):
        self.from_inner = False
        return Decision(None, self._own(), reason)

    def _yaw(self, degrees, reason):
        """Queue a turn in steps of at most 90 degrees (the flight allowlist)."""
        left = abs(round(degrees))
        while left >= 1:
            step = min(90, left)
            self.queue.append((f"{'cw' if degrees > 0 else 'ccw'} {step}", reason))
            left -= step

    def _vertical(self, cm, reason):
        """Queue a height change in steps of 20-60 cm; under 20 cm is left to the planner."""
        left = abs(round(cm))
        while left >= 20:
            step = min(60, left)
            if 0 < left-step < 20:                # never leave a rest under the SDK minimum
                step = left-20
            self.queue.append((f"{'up' if cm > 0 else 'down'} {step}", reason))
            left -= step

    def _closes(self, label):
        return self.close_m is not None and self.labels.index(label) < self.close_count

    def _planner(self, label):
        """The print's planner. Before a close-in it stops 40 cm short of close_m, so that two
        steps of about 20 cm are left."""
        base = self.last_config if self.last_config is not None and label == self.labels[-1] else self.c
        stand_off = max(base.stand_off_m, self.close_m+.50) if self._closes(label) else base.stand_off_m
        return StepPlanner(replace(base, label=label, stand_off_m=stand_off))

    def _fresh(self, label):
        """A planner for the next target that starts where the aircraft is: it turns at this
        height first if it has to search."""
        self.finished_commands += self.inner.commands
        self.inner = self._planner(label)
        self.inner.level_index, self.inner.level_goal = -1, None
        self.k_samples, self.looked = [], False

    def applied(self, command, reply):
        verb, value = check_command(command)
        if reply == "ok" and self.last_yaw is None and verb in ("cw", "ccw"):
            self.heading += value if verb == "cw" else -value       # no IMU yaw: count the turns
        if self.from_inner:
            return self.inner.applied(command, reply)
        if reply == "ok" and self.leaving and verb == "back":
            self.left_cm += value
        if reply == "ok":
            self.retries = 0
        elif self.stage == "close":
            # Never repeat a step toward the wall blind: the next look decides again.
            if self.close["failed"] < 2 and verb == "forward":
                self.close["failed"] += 1
                self.close["steps"] -= 1
        elif self.retries < 2:
            self.retries += 1
            self.queue.insert(0, (command, self.last_reason))

    # -- one observation -----------------------------------------------------------
    def decide(self, observations):
        """observations: {label: StepObservation} of one hover, for every label of the tour."""
        if self.outcome:
            return Decision(None, "tour", self.outcome, self.outcome)
        obs = observations[self.label]
        if obs.yaw_deg is not None:
            if self.last_yaw is not None:
                self.heading += wrap(obs.yaw_deg-self.last_yaw)
            self.last_yaw = obs.yaw_deg
        floor = self.c.minimum_m+.05
        if self.leaving and (obs.tof is not None and obs.tof >= floor or obs.tof is None and self.left_cm >= 30):
            self.leaving = False                    # backed away from the close-in distance
        if self.stage == "close" or self.leaving:
            floor = self.close_m-self.close_tol_m
        if self.stage in ("transit", "look", "close") or self.queue or self.pause:      # the tour's own moves
            if obs.tof is not None and obs.tof < floor:
                if self.queue and self.queue[0][0].startswith("back"):
                    return self._issue(*self.queue.pop(0))      # the retreat already planned: keep the rest of it
                self.queue.clear()
                return self._issue("back 20", "too_close")
        if self.pause:
            self.pause -= 1
            return self._wait("at_target")
        if self.queue:
            return self._issue(*self.queue.pop(0))
        return getattr(self, "_"+self.stage)(observations)

    # -- survey ----------------------------------------------------------------------
    def _record(self, observations):
        for label in self.labels:
            o = observations[label]
            box = o.box if o.box is not None else o.glimpse if self.c.glimpse else None
            if box is None:
                continue
            ex_deg = math.degrees(math.atan(2*(box[0]-.5)*self.tan_half))
            cut = box[0]-box[2]/2 < .02 or box[0]+box[2]/2 > .98
            new = Sighting(label, self.heading+ex_deg, ex_deg, box[1], box[3], o.height_cm,
                           o.conf if o.box is not None and o.conf is not None else 0., o.seen,
                           weak=o.box is None or cut)
            old = self.sightings.get(label)
            if old is None or (old.weak and not new.weak) or (old.weak == new.weak and abs(new.ex_deg) < abs(old.ex_deg)):
                self.sightings[label] = new
                self.events.append(dict(kind="sighting", **{k: round(v, 3) if isinstance(v, float) else v
                                                             for k, v in asdict(new).items()}))

    def _survey(self, observations):
        self._record(observations)
        if all(label in self.sightings and not self.sightings[label].weak for label in self.labels):
            return self._survey_done("all_seen", observations)
        first = self.sightings.get(self.labels[0])
        if first is not None and not first.weak:
            self.views_since_first += 1
            if self.views_since_first > self.survey_extra_views:
                return self._survey_done("enough_views", observations)
        hidden = replace(observations[self.label], box=None, seen=0., conf=None, glimpse=None)
        decision = self.inner.decide(hidden)
        if decision.outcome:
            return self._survey_done("pattern_done", observations)
        if self.inner.level_index >= 1 and not self.first_level_done:
            # One full turn on the first level. With the first target seen, the flight starts;
            # a target still missing is searched for from the first one.
            self.first_level_done = True
            if self.labels[0] in self.sightings:
                return self._survey_done("first_level_done", observations)
        self.from_inner = True
        return Decision(decision.command, "survey", decision.reason)

    def _survey_done(self, why, observations):
        self.events.append(dict(kind="survey_done", why=why, seen=sorted(self.sightings),
                                missing=[label for label in self.labels if label not in self.sightings]))
        exhausted = why == "pattern_done"
        for label in self.labels:
            sighting = self.sightings.get(label)
            if sighting is None:
                if exhausted or label == self.labels[0]:
                    self._result(label, "not_found")
                    continue
                break       # not seen yet, and the pattern is not finished: after the first target
            self._fresh(label)
            obs = observations[label]
            if obs.box is None:
                # Back to the look that saw it: its level, then its bearing.
                if sighting.height_cm is not None and obs.height_cm is not None:
                    self._vertical(sighting.height_cm-obs.height_cm, "to_sighting")
                turn = wrap(sighting.bearing-self.heading)
                if abs(turn) >= 3:
                    self._yaw(turn, "to_sighting")
            self.stage = "approach"
            self.events.append(dict(kind="target", label=label, via="sighting"))
            return self._wait("survey_done")
        return self._finish()

    # -- approach --------------------------------------------------------------------
    def _approach(self, observations):
        obs = observations[self.label]
        box = obs.box
        if (box is not None and obs.tof is not None and abs(box[0]-.5) < .25
                and box[1]-box[3]/2 > .02 and box[1]+box[3]/2 < .98):
            self.k_samples.append(obs.tof*box[3])       # this print's box height x range
        decision = self.inner.decide(obs)
        if decision.outcome:
            if decision.outcome == "arrived" and self._closes(self.label):
                self.stage = "close"
                self.close = dict(steps=0, done=False, failed=0, waits=0, hold=self.close_hold, first=None, redone=False, from_tof=obs.tof)
                return self._close(observations)
            return self._target_done(decision.outcome, observations)
        self.from_inner = True
        return decision

    # -- close-in ----------------------------------------------------------------------
    def _close_step(self, rest):
        """Centimetres of the next forward step with `rest` metres to go, or None when no step of
        20 cm or more brings the aircraft nearer to close_m."""
        if rest >= .40:
            return max(20, min(40, round((rest-.22)*100)))      # leave about 22 cm for the last step
        if rest >= .20:
            return round(rest*100)
        # Under 20 cm to go: the SDK minimum, if the aircraft's usual shortfall keeps it from ending inside.
        return 20 if rest-.20*min(1., self.inner._move_scale()) >= -.01 else None

    def _close(self, observations):
        """From the planner's stand-off to close_m by the forward ToF, a look after every step. Then on:
        the look that ends the close-in and the one after it are all the time spent that near the wall."""
        k, obs = self.close, observations[self.label]
        if not k["done"]:
            if obs.tof is None and k["waits"] < 2:
                k["waits"] += 1
                return self._wait("close_no_range")
            # The last step is sized from two looks, and the shorter reading counts: one hover's
            # ToF replies share an error of about 1 cm (November 13 sweep), and reading long ends near the wall.
            tof = obs.tof if obs.tof is None or k["first"] is None else min(obs.tof, k["first"])
            step = None if tof is None or k["steps"] >= 3 else self._close_step(tof-self.close_m)
            if step and tof-self.close_m < .40 and k["first"] is None:
                k["first"] = obs.tof
                return self._wait("close_check")
            k["first"] = None
            if step:
                k["steps"] += 1
                return self._issue(f"forward {step}", "close_in")
            if tof is not None and tof-self.close_m >= self.close_redo_m and not k["redone"] and k["steps"] < 3:
                # Too far for the goal and too near for a 20 cm step: back 20 cm, then one step of 28 cm or more.
                k["redone"] = True
                return self._issue("back 20", "close_redo")
            k["done"] = True
            self.events.append(dict(kind="close", label=self.label, goal_m=self.close_m, steps=k["steps"],
                                    stand_off_m=self.inner.c.stand_off_m, from_tof_m=k["from_tof"], tof_m=obs.tof))
        if k["hold"]:
            k["hold"] -= 1
            return self._wait("close_hold")
        reckoned = obs.tof if obs.tof is not None else self.close_m if k["steps"] else k["from_tof"]
        self.leaving, self.left_cm = True, 0
        return self._target_done("arrived", observations, reckoned, pause=0)

    def _result(self, label, outcome):
        self.results.append((label, outcome))
        self.events.append(dict(kind="target_done", label=label, outcome=outcome, commands=self.commands))

    def _target_done(self, outcome, observations, tof=None, pause=None):
        """tof: the range to use if this look has none (after a close-in). pause: looks to hold here."""
        done = self.label
        self._result(done, outcome)
        visited = {label for label, _ in self.results}
        rest = [label for label in self.labels if label not in visited]
        if not rest or outcome == "timeout":
            return self._finish()
        plan = self._plan_crossing(done, rest[0], outcome)
        tof = observations[done].tof if observations[done].tof is not None else tof
        normal = self._normal() if outcome == "arrived" else None
        self._fresh(rest[0])
        if plan:
            plan["start_tof"] = tof
            self.stage, self.transit = "transit", plan
            self.events.append(dict(kind="target", label=rest[0], via="crossing",
                                    **{k: round(v, 3) if isinstance(v, float) else v for k, v in plan.items()
                                       if k in ("lateral_m", "height_cm", "perp_m", "normal")}))
        elif outcome == "arrived":
            self._start_look(tof, "no_map", normal)
        else:
            # The planner ended somewhere else than at a print: its successor searches from there.
            self.stage = "approach"
            self.events.append(dict(kind="target", label=rest[0], via="search"))
        self.pause = pause if pause is not None else self.pause_observations if outcome == "arrived" else 0
        return self._wait("at_target" if outcome == "arrived" else "next_target")

    # -- look ------------------------------------------------------------------------
    def _normal(self):
        """Heading that faces the wall squarely, in the tour's frame; None before the planner squared."""
        planner = self.inner
        if not planner.squared or planner.normal_heading is None:
            return None
        return planner.normal_heading+self.heading-planner.heading

    def _start_look(self, tof, why, normal):
        """Back straight off to retreat_m; the views follow in _look."""
        self.stage, self.looked = "look", True
        self.look = dict(turns=[-30, -30, 90, 30], heights=None, side=1, normal=normal,
                         range_m=None if tof is None else max(tof, self.retreat_m))
        left = 0 if tof is None else round((self.retreat_m-tof)*100)
        while left >= 20:
            step = min(100, left)
            if 0 < left-step < 20:
                step = left-20
            self.queue.append((f"back {step}", "look_back"))
            left -= step
        self.events.append(dict(kind="target", label=self.label, via="look", why=why))

    def _look(self, observations):
        c, look = self.c, self.look
        obs = observations[self.label]
        if obs.box is not None or (c.glimpse and obs.glimpse is not None):
            if obs.box is not None and look["normal"] is not None and look["range_m"] is not None:
                off = wrap(self.heading+math.degrees(math.atan(2*(obs.box[0]-.5)*self.tan_half))-look["normal"])
                if 20 <= abs(off) <= 70:
                    # Seen on a slant: square up and strafe in front of it before the approach.
                    lateral = look["range_m"]*math.tan(math.radians(off))
                    self.stage = "transit"
                    self.transit = dict(lateral_m=lateral, height_cm=None, perp_m=look["range_m"], range_m=look["range_m"],
                                        normal=look["normal"], backed=True, turns=0, climbs=0, strafes=0, clearances=0)
                    self.events.append(dict(kind="look_seen", label=self.label, off_normal_deg=round(off, 1),
                                            lateral_m=round(lateral, 3)))
                    return self._transit(observations)
            self.stage = "approach"
            return self._approach(observations)
        if look["heights"] is None:
            look["heights"] = [h for h in c.search_heights_cm if c.free_height and obs.height_cm is not None
                               and abs(h-obs.height_cm) > 25]
        if not look["turns"]:
            if not look["heights"] or obs.height_cm is None:
                return self._target_done("not_found", observations)
            # The next level, sweeping back the other way from where this one ended.
            look["side"] = -look["side"]
            look["turns"] = [30*look["side"]]*4
            self._vertical(look["heights"].pop(0)-obs.height_cm, "look_level")
            if self.queue:
                return self._issue(*self.queue.pop(0))
        turn = look["turns"].pop(0)
        return self._issue(f"{'cw' if turn > 0 else 'ccw'} {abs(turn)}", "look")

    def _plan_crossing(self, done, following, outcome):
        a, b = self.sightings.get(done), self.sightings.get(following)
        normal = self._normal()
        if outcome != "arrived" or a is None or b is None or normal is None:
            return None
        k = statistics.median(self.k_samples) if self.k_samples else self.c.size_k
        first_range = k/max(a.box_h, .02)/math.cos(math.radians(a.ex_deg))
        result = crossing(a, b, normal, first_range, self.c.tilt_deg, self.tan_half_v)
        if result is None or abs(result[0]) > 3.5:
            return None
        lateral, height, perp = result
        return dict(lateral_m=lateral, height_cm=height, perp_m=perp, range_m=self.transit_m, normal=normal,
                    backed=False, turns=0, climbs=0, strafes=0, clearances=0)

    # -- crossing --------------------------------------------------------------------
    def _transit(self, observations):
        c, t = self.c, self.transit
        obs = observations[self.label]
        if not t["backed"]:
            t["backed"] = True
            tof = obs.tof if obs.tof is not None else t.get("start_tof")
            if tof is not None and tof < self.transit_m-.15:
                return self._issue(f"back {max(20, round((self.transit_m-tof)*100))}", "transit_back")
        error = wrap(t["normal"]-self.heading)
        if abs(error) > 3 and t["turns"] < 3:
            # Strafing along a turned axis would change the distance to the wall.
            t["turns"] += 1
            return self._issue(f"{'cw' if error > 0 else 'ccw'} {min(90, round(abs(error)))}", "transit_heading")
        if obs.box is not None:
            # In view: what is left to strafe is measured, no longer reckoned.
            depth = obs.tof if obs.tof is not None else t["range_m"]
            t["lateral_m"] = depth*2*(obs.box[0]-.5)*self.tan_half
        elif (c.free_height and t["height_cm"] is not None and obs.height_cm is not None and t["climbs"] < 3):
            goal = t["height_cm"]+100*self.transit_m*math.tan(math.radians(c.tilt_deg))
            diff = max(c.min_height_cm, min(c.max_height_cm, goal))-obs.height_cm
            if abs(diff) >= 20:
                t["climbs"] += 1
                return self._issue(f"{'up' if diff > 0 else 'down'} {min(60, round(abs(diff)))}", "transit_level")
        if abs(t["lateral_m"]) >= .20 and t["strafes"] < 8:
            if obs.tof is not None and obs.tof < c.strafe_clearance_m and t["clearances"] < 3:
                t["clearances"] += 1
                return self._issue("back 20", "transit_clearance")
            step = min(.80, abs(t["lateral_m"]))
            right = t["lateral_m"] > 0
            t["lateral_m"] -= step if right else -step
            t["strafes"] += 1
            return self._issue(f"{'right' if right else 'left'} {round(step*100)}", "transit_strafe")
        if obs.box is None and not (c.glimpse and obs.glimpse is not None) and not self.looked:
            # The crossing ended without the print in view: no searching from this close.
            self._start_look(obs.tof, "not_in_view", t["normal"])
            return self._issue(*self.queue.pop(0)) if self.queue else self._look(observations)
        self.stage = "approach"
        return self._approach(observations)

    # -- end ---------------------------------------------------------------------------
    def _finish(self):
        arrived = sum(outcome == "arrived" for _, outcome in self.results)
        if arrived == len(self.labels):
            self.outcome = "arrived"
        elif arrived:
            self.outcome = "partial"
        else:
            self.outcome = self.results[-1][1] if self.results else "not_found"
        self.from_inner = False
        return Decision(None, "tour", self.outcome, self.outcome)

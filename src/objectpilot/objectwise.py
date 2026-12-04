"""Stop-and-go approach to a real object: a bottle on a table, a backpack on a chair.

`ObjectPlanner` is `stepwise.StepPlanner` with the wall taken out. It keeps the search on
height levels, the yaw-centering, the height alignment on the box and the hold at arrival.
It drops the ToF sweep, the square-up and the strafes: an object has no wall normal, and the
forward ToF beam (about 25 degrees wide) may pass a small object and read whatever stands
behind it.

Range therefore comes from the box: `range = k / box height`, with k the box height x range
of this object. k starts from a typical height of the class (or a tape-measured height) and
is measured in flight, without a dedicated manoeuvre where possible:

- every vertical move between two hovers that see the whole object is a parallax
  measurement. The downward ToF gives the height change dz, the box row gives the change of
  the vertical angle, and `range = dz / (tan a2 - tan a1)` whatever the object's size;
- every forward or back step is a second one: the box grows from h1 to h2 over a step d,
  so `k = d h1 h2 / (h2 - h1)`.

The samples are averaged in log space, weighted by their uncertainty. While only the class
height is known the planner makes a deliberate vertical move (`measure_range`) and keeps
its forward steps short by `caution_sd` standard deviations.

The box range reaches the object's outline: the front of a boxy object, nearer the middle
of a round one. The forward ToF is a check on it, never its source: a valid reading nearer
than the box range, or within `tof_agree` beyond it, replaces it (the beam is on the
object, or something is nearer than the box says); a farther reading is the background and
is ignored; a reading under the minimum backs off, as in StepPlanner. The floor is a second
check: the object's foot cannot be below it, which bounds the range of anything seen from
above and is the range of an object standing on the floor.

Outcomes besides StepPlanner's: `target_out_of_reach` (it cannot be kept in frame from
any height the aircraft may fly at) and `target_lost` (found and lost three times).

Arrival: the object yaw-centered, on the image center vertically where the height limits
allow, and the range within `arrival_range_m` of the goal for three hovers. The goal is the
stand-off, or farther for two kinds of object: a large one stops where its box fills
`max_box_h` of the frame height, and one too low for the lowest flight height (on the
floor) where its lower edge is still inside the frame.

This module only decides; objectpilot.objectsim is its test world and
objectpilot.object_approach flies it. Method and limits: research/OBJECT_APPROACH.md.
"""
from dataclasses import dataclass, replace
import math

from .stepwise import StepConfig, StepPlanner, check_command

# Typical heights in metres of detector classes worth flying to. A starting point only: the
# planner measures the object in flight, and --object-height-cm replaces the table entry.
OBJECT_HEIGHT_M = {"cup": .10, "bottle": .22, "wine glass": .18, "vase": .25, "bowl": .08, "book": .22,
                   "teddy bear": .28, "sports ball": .22, "handbag": .28, "backpack": .45, "potted plant": .35,
                   "laptop": .23, "clock": .25, "suitcase": .55, "chair": .85}
DEFAULT_HEIGHT_M = .20


@dataclass
class ObjectConfig(StepConfig):
    stand_off_m: float = .60        # an estimated range, so 10 cm more than for the prints
    minimum_m: float = .40
    arrival_range_m: float = .08
    free_height: bool = True
    search_both_sides: bool = True
    glimpse: bool = True
    square: bool = False
    search_heights_cm: tuple = (130., 90.)   # tables and stools: lower than the print levels
    candidate_step_m: float = .30
    level_range_tol: float = .08
    object_height_m: float | None = None     # tape-measured height of the object; None: OBJECT_HEIGHT_M
    prior_sd: float = .35           # relative uncertainty of a class height (a mug or an espresso cup)
    known_sd: float = .12           # ... of a tape-measured one: the box is not exactly the object
    move_scale: float = .91         # share of a commanded horizontal step the TT flies (November 13: 0.913)
    move_sd: float = .12            # scatter of that share (November 13: 0.106)
    box_sd: float = .015            # relative scatter of the median box height of one hover
    angle_sd: float = .012          # scatter of tan(vertical angle) between hovers: 0.7 degrees (November 13-16)
    height_sd_m: float = .015       # scatter of the downward-ToF height of one hover
    sample_sd: float = .30          # a measurement less certain than this is not used
    parallax_sd: float = .25        # size uncertainty above which a deliberate vertical move measures the range
    parallax_tan: float = .15       # that move changes tan(vertical angle) by this much (20-40 cm)
    max_probes: int = 2
    max_losses: int = 3             # the target found and lost again this often: give up
    caution_sd: float = 1.5         # forward steps aim at the goal as if the object were this many sd nearer
    max_step_m: float = .60
    final_entry_m: float = .30      # this close to the goal: final phase
    tof_agree: float = .12          # a forward ToF reading up to this share beyond the box range is the object
    max_box_h: float = .60          # a large object is approached until its box fills this much of the frame height
    view_edge: float = .42          # with the height limits binding, the box may reach this far from the image center
    max_goal_m: float = 1.6         # an object that can only be kept in frame from farther away is out of reach


class SizeEstimate:
    """k = box height x range of one object, in log space: a prior and measurements with uncertainties."""

    def __init__(self, k, sd):
        self.samples = [(math.log(k), sd, "prior")]

    def add(self, k, sd, source):
        self.samples.append((math.log(k), max(sd, .03), source))

    def _fit(self):
        weights = [1/sd**2 for _, sd, _ in self.samples]
        mean = sum(w*x for w, (x, _, _) in zip(weights, self.samples))/sum(weights)
        # Samples that disagree by more than their own uncertainties widen the result.
        spread = math.sqrt(sum(w*(x-mean)**2 for w, (x, _, _) in zip(weights, self.samples))/sum(weights))
        return mean, max(1/math.sqrt(sum(weights)), spread)

    @property
    def k(self):
        return math.exp(self._fit()[0])

    @property
    def sd(self):
        return self._fit()[1]

    def report(self):
        return dict(k=round(self.k, 4), sd=round(self.sd, 3),
                    samples=[[source, round(math.exp(x), 4), round(sd, 3)] for x, sd, source in self.samples])


def whole(box, margin=.02):
    """True if the box touches no image edge: a cut box reads small and off center."""
    return (box[0]-box[2]/2 > margin and box[0]+box[2]/2 < 1-margin
            and box[1]-box[3]/2 > margin and box[1]+box[3]/2 < 1-margin)


def stop_range(range_m, box_h, config):
    """Range to stop at, before the height limits: the stand-off, or where the box (box_h of the
    frame height from range_m) fills max_box_h of it."""
    return max(config.stand_off_m, range_m*box_h/config.max_box_h)


def fit_height(goal_m, z_m, foot_m, top_m, config, tan_half_v):
    """(range to stop at, lens height there), for an object centered z_m above the floor, from foot_m to top_m.

    Normally goal_m and the height that puts the object on the image center there. When the
    height limits keep the lens off that height, the object would leave the frame at goal_m:
    the lens goes to the limit and the range is the nearest that keeps the object's far edge
    (its foot from above, its top from below) within view_edge of the image center, with the
    lens anywhere inside the height tolerance. Range None: no such range.
    """
    tilt = math.radians(config.tilt_deg)
    lens = z_m+goal_m*math.tan(tilt)
    low, high = config.min_height_cm/100, config.max_height_cm/100
    edge = math.atan(2*config.view_edge*tan_half_v)
    if lens < low:
        return max(goal_m, (low+config.level_tol_m-foot_m)/math.tan(tilt+edge)), low
    if lens > high:
        up = math.tan(edge-tilt)                    # the top of the view clears the horizon by a few degrees
        return (max(goal_m, (top_m-high+config.level_tol_m)/up) if up > 0 else None), high
    return goal_m, lens


class ObjectPlanner(StepPlanner):
    def __init__(self, config=None):
        super().__init__(config or ObjectConfig())
        c = self.c
        height = c.object_height_m or OBJECT_HEIGHT_M.get(c.label, DEFAULT_HEIGHT_M)
        self.size = SizeEstimate(height/(2*self.tan_half_v), c.known_sd if c.object_height_m else c.prior_sd)
        # StepPlanner steps toward a weak search candidate while its box is under sweep_box_h:
        # here, only while the class height puts the object far away.
        self.c = replace(c, sweep_box_h=self.size.k/(c.stand_off_m+2*c.candidate_step_m+.30))
        self.before = None              # (box, lens height in cm, command) of the hover before the last command
        self.moved = False
        self.probes = self.close_backoffs = self.losses = 0
        # For the log: range used, range from the box alone, range to stop at.
        self.range_m = self.box_range_m = self.goal_m = None
        self.tof_used = self.floor_used = False

    # -- size and range ---------------------------------------------------------
    def _tan_below(self, box, row=None):
        """Tangent of the angle below the horizon of an image row; default: the box center."""
        row = box[1] if row is None else row
        return math.tan(math.radians(self.c.tilt_deg)+math.atan(2*(row-.5)*self.tan_half_v))

    def _measure(self, obs):
        """One size sample from the last command, if both hovers saw the whole object."""
        c = self.c
        before, self.before = self.before, None
        moved, self.moved = self.moved, False
        if before is None or not moved or obs.box is None:
            return
        first, height, command = before
        if first is None or command is None or not (whole(first) and whole(obs.box)):
            return
        verb, value = check_command(command)
        if verb in ("up", "down") and height is not None and obs.height_cm is not None:
            dz = (obs.height_cm-height)/100
            dt = self._tan_below(obs.box)-self._tan_below(first)
            if abs(dz) >= .12 and dz*dt > 0:             # a climb moves the object down the frame
                sd = math.hypot(c.angle_sd*math.sqrt(2)/abs(dt), c.height_sd_m*math.sqrt(2)/abs(dz))
                if sd <= c.sample_sd:
                    # Both hovers are at the same range. The one that looks down on the object
                    # more steeply also sees its top, so the smaller box is the truer height.
                    self.size.add(min(first[3], obs.box[3])*dz/dt, sd, "parallax")
        elif verb in ("forward", "back"):
            d = value/100*c.move_scale*(1 if verb == "forward" else -1)
            dh = obs.box[3]-first[3]
            if d*dh > 0:
                sd = math.hypot(c.move_sd, c.box_sd*math.sqrt(2)*obs.box[3]/abs(dh))
                if sd <= c.sample_sd:
                    self.size.add(d*first[3]*obs.box[3]/dh, sd, verb)

    def _target(self, obs, box):
        """(range, range to stop at, lens height there) of this hover."""
        c = self.c
        rng = self.box_range_m = self.size.k/max(box[3], .02)
        self.tof_used = (obs.tof is not None and abs(box[0]-.5) <= .10
                         and obs.tof <= self.box_range_m*(1+c.tof_agree))
        if self.tof_used:
            rng = obs.tof
        if obs.height_cm is not None:
            # Nothing stands below the floor: the object's foot, seen this far below the horizon
            # from this height, is at most this far away. It is the range of an object on the
            # floor, whose box seen from above is taller than its size says.
            foot = self._tan_below(box, min(box[1]+box[3]/2, 1.))
            self.floor_used = foot > .05 and obs.height_cm/100/foot < rng
            if self.floor_used:
                rng = obs.height_cm/100/foot
        goal, lens = stop_range(rng, box[3], c), None
        if obs.height_cm is not None:
            # Heights of the object's middle, foot and top from this hover's box rows: all scale
            # with the range, so where a low object's stop lies depends on the box position in
            # the frame and not on the size estimate. A cut edge lies beyond the frame.
            top, foot = box[1]-box[3]/2, box[1]+box[3]/2
            top, foot = -.05 if top < .02 else top, 1.05 if foot > .98 else foot
            z, foot, top = (max(0., obs.height_cm/100-rng*self._tan_below(box, row)) for row in (box[1], foot, top))
            goal, lens = fit_height(goal, z, foot, top, c, self.tan_half_v)
        self.range_m, self.goal_m = rng, goal
        return rng, goal, lens

    def _align(self, obs, box, rng, lens, holding=False):
        """One vertical move toward the arrival height, or None when level (or no height, or too close)."""
        c = self.c
        if lens is None or (obs.tof is not None and obs.tof < c.minimum_m+.10):
            return None
        error = lens-obs.height_cm/100
        cut_top, cut_bottom = box[1]-box[3]/2 < .02, box[1]+box[3]/2 > .98
        if cut_top != cut_bottom and box[3] < c.max_box_h:
            # Cut at one image edge: the true center lies farther out than the box reads. (A box
            # that fills the frame is too near, which the range corrects, not the height.)
            error = max(error, .20) if cut_top else min(error, -.20)
        tolerance = (max(c.level_tol_m, c.level_range_tol*rng)*(c.hold_slack if holding else 1.)
                     * (c.budget_widen if self.level_steps >= c.fine_budget else 1.))
        if abs(error) <= tolerance:
            return None
        if self.reached_final and abs(error) < .20:
            self.level_steps += 1
        return self._climb(obs, error, "level")

    def _move_scale(self):
        return self.c.move_scale

    # -- decision ---------------------------------------------------------------
    def decide(self, obs):
        self.box_range_m, self.tof_used, self.floor_used = None, False, False   # set by a hover that ranges the target
        self._measure(obs)
        if obs.box is not None:
            self.close_backoffs = 0
        decision = super().decide(obs)
        self.before = None if decision.outcome else (obs.box, obs.height_cm, decision.command)
        return decision

    def applied(self, command, reply):
        super().applied(command, reply)
        self.moved = reply == "ok"

    def _lost(self, obs):
        c = self.c
        near = self.range_m is not None and self.range_m < (self.goal_m or c.stand_off_m)+.30
        if near and self.waits >= 2 and self.close_backoffs < 2:
            # Lost close to the object: it left the frame, and turning away cannot find it. An
            # object gives no ToF reading to say so, so the last range estimate decides.
            self.close_backoffs += 1
            self.waits = 0
            self.queue.clear()
            return self._issue("back 25", "lost_close_back_off")
        searching = self.phase == "search"
        decision = super()._lost(obs)
        if self.phase == "search" and not searching:
            # Lost for good: one turn at this height, not every level again. A target lost three
            # times is at the edge of what the detector finds (a small cup beyond 1.5 m).
            self.losses += 1
            if self.losses >= c.max_losses:
                return self._end("target_lost")
            self.level_index = len(c.search_heights_cm)-1
        return decision

    def _out_of_reach(self, goal):
        return goal is None or goal > self.c.max_goal_m

    def _face(self, obs, box):
        c = self.c
        if box is None:
            return self._lost(obs)
        self.lost_turns = 0
        ex = box[0]-.5
        if abs(ex) > c.center_x:
            return self._yaw_to_ex(ex, "face_target")
        rng, goal, lens = self._target(obs, box)
        level = self._align(obs, box, rng, lens)
        if level:
            return level
        if (self.size.sd > c.parallax_sd and self.probes < c.max_probes and obs.height_cm is not None
                and whole(box)):
            # Only the class height so far: a vertical move measures the range by parallax.
            self.probes += 1
            dz = max(.20, min(.40, c.parallax_tan*rng))
            shift = dz/rng/(2*self.tan_half_v)            # the box moves this far down the frame on a climb
            up = c.max_height_cm-obs.height_cm >= 100*dz and box[1]+box[3]/2+shift < .93
            down = obs.height_cm-c.min_height_cm >= 100*dz and box[1]-box[3]/2-shift > .07
            if up or down:
                return self._climb(obs, dz if up else -dz, "measure_range")
        if self._out_of_reach(goal):
            return self._end("target_out_of_reach")
        remaining = rng-goal
        if remaining <= c.final_entry_m:
            self.phase = "final"
            return self._final(obs, box)
        cautious = rng*(1-c.caution_sd*self.size.sd)-goal
        return self._forward(obs, min(c.max_step_m, remaining, max(cautious, .20)), "approach")

    def _final(self, obs, box):
        c = self.c
        if box is None:
            return self._lost(obs)
        self.reached_final = True
        ex = box[0]-.5
        if abs(ex) > c.arrival_x:
            self.hold = 0
            return self._yaw_to_ex(ex, "center_yaw")
        rng, goal, lens = self._target(obs, box)
        level = self._align(obs, box, rng, lens, holding=self.hold > 0)
        if level:
            self.hold = 0
            return level
        if self._out_of_reach(goal):
            return self._end("target_out_of_reach")
        error = rng-goal
        if error > c.final_entry_m+.25:
            self.phase, self.hold = "face", 0
            return self._face(obs, box)
        if abs(error) <= self._range_tol(holding=self.hold > 0):
            self.hold += 1
            if self.hold >= c.hold_observations:
                return self._end("arrived")
            return self._wait("arrival_hold")
        self.hold = 0
        if abs(error) < .25:
            self.fine_steps += 1
        if error >= .20:
            return self._forward(obs, min(.40, error), "final_approach")
        # Less than one 20 cm step: move away first, then back in (both legs fall short alike).
        cm = round(abs(error)*100/c.move_scale)
        if error > 0:
            self.queue.append(f"forward {cm+20}")
            return self._issue("back 20", "final_fine")
        if cm >= 20:
            return self._issue(f"back {min(cm, 50)}", "final_back")
        self.queue.append("forward 20")
        return self._issue(f"back {cm+20}", "final_fine")

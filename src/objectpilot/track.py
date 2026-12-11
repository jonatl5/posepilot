"""Continuous tracking of one moving target after the approach: estimate, predict, command.

No hover-and-decide loop here. Detections arrive whenever the detector finishes a frame; a
control tick every 50 ms turns the latest estimate into one `rc` command (left/right,
forward/back, up/down, yaw; -100..100). This file has no I/O: objectpilot.track_flight
connects it to the aircraft and objectpilot.tracksim to a test world.

Frame. Everything is kept in a frame fixed where tracking began: n along the wall normal
the approach found (`normal_deg`; without one, the heading at the first tick), l to the
right, z up. The aircraft's own place in it is modelled from its commands (it acts on a
command `delay_s` late, then follows it with a first-order lag) and the state-stream yaw.
Its height is the modelled climb corrected by the state-stream height: that reading is the
distance to whatever is under the aircraft, so a change the aircraft cannot have flown is
taken as a change of the floor, not of the height (`height_jump_m`).

Estimate. A detection gives the target's place relative to the lens: depth from the box
height (corrected for where an upright flat print sits in the image of the tilted camera),
sideways and vertical offset from the box center. Of several boxes the one that is as tall
as the last one is the target; a taller box around it is the sheet it is printed on. Added to the aircraft's own place
at the frame's exposure, that is the target's place in the frame above, which does not move
when the aircraft does. The exposure is `latency_s` before the frame reached the detector;
the aircraft's own yaw, height and place then are read from a short history. An alpha-beta
filter per coordinate keeps position and velocity: the velocity is the target's own motion.

Predict and command. A command sent now has most of its effect `delay_s` + `lag_s` later
(0.7 s on this aircraft). Each tick extrapolates the target to that moment, works out where
the commands already sent will have taken the aircraft by then, and commands
    velocity = gain x (where the aircraft should be - where it will be) + the target's velocity.
The second term moves the aircraft with a steadily moving target instead of trailing it;
counting the commands already sent keeps it from answering one error many times over.
Where it should be:
  follow="strafe": `distance_m` in front of the target along n. The aircraft slides sideways
      with the target and keeps the heading of n, square to the wall. It turns away from that
      heading only as far as keeps the target within `view_deg` of the image center while it
      catches up, and turns back. (`square=False`: the yaw points at the target instead, and
      nothing brings the heading back.)
  follow="yaw": `distance_m` from the target on the line of sight. The aircraft turns to face
      the target and moves only forward and back, never sideways.
Up/down keeps the target at the image height it had when tracking began.

Lost target. For `coast_s` the command follows the prediction. Then the aircraft stops
translating; if the target was near a side edge of the image it turns that way (`turn_s`),
otherwise it holds still. Then it hovers. track_flight ends the flight after `lost_s`.

Limits inside the controller (track_flight adds its own): speed caps, a slew limit, forward
speed that falls to zero at `stop_m` of clearance (forward ToF or the estimated range) and
reverses inside it, vertical speed that falls to zero at the height limits, and a leash on
the modelled distance from where tracking began. Nothing senses an obstacle beside the
aircraft: sideways only the leash and the speed cap limit it.

The response of this aircraft to `rc` in TrackConfig (speed per unit, delay, lag) is an
estimate from one flight, December 3, 2026; left/right was not measured in it. `Probe`
measures sign and speed per unit with small opposite pulses before every tracking.
"""
from collections import deque
from dataclasses import dataclass, replace
import math


def clamp(value, low, high):
    return max(low, min(high, value))


def wrap(degrees):
    return (degrees+180) % 360-180


@dataclass
class TrackConfig:
    label: str = "cup"
    follow: str = "strafe"          # "strafe": stay in front of the target; "yaw": turn to it, never sideways
    hfov_deg: float = 54.
    vfov_deg: float = 41.8
    tilt_deg: float = 11.5
    distance_m: float = .90         # lens-to-target distance held while tracking
    flat_target: bool = True        # the target is an upright flat print (see flat_factor)
    size_k: float = .246            # box height x range; replaced by the arrival hover's own value
    latency_s: float = .20          # age of a frame when it reaches the detector (December 3 flight: 0.20-0.25 s against the state yaw)
    lead_s: float = .10             # aim this far ahead of now: the state stream's own age
    feed_forward: float = .5        # share of the target velocity added to the command; 0: react only (see TRACKING.md)
    # Gains: speed per unit of predicted error.
    yaw_gain: float = 1.5           # deg/s per degree
    position_gain: float = .9       # m/s per metre, along n and l
    height_gain: float = 1.0        # m/s per metre
    # The aircraft's response to rc, from the December 3 flight (runs/track-02); Probe measures the
    # speeds again before every tracking. Left/right was not measured in that flight.
    yaw_dps_per_unit: float = .5
    move_ms_per_unit: float = .011
    strafe_ms_per_unit: float = .01
    climb_ms_per_unit: float = .005
    delay_s: float = .25            # nothing happens for this long after a command
    lag_s: float = .45              # then the speed follows with this time constant
    own_ahead: bool = True          # steer by where the commands already sent will have taken the aircraft
    square: bool = True             # follow="strafe": hold the heading of the wall normal (December 7: tracked 9 degrees off it)
    view_deg: float = 12.           # and leave it only to keep the target this near the image center line
    # Caps in rc units, and how fast a channel may change.
    max_yaw: int = 60
    max_forward: int = 28
    max_back: int = 32
    max_strafe: int = 30
    max_vertical: int = 40
    slew_per_s: float = 120.
    # Filters (position share, velocity share per update) and the velocity limit.
    depth_ab: tuple = (.25, .03)    # along n: from the box height, the noisier measurement
    side_ab: tuple = (.40, .08)
    height_ab: tuple = (.40, .08)
    max_speed_ms: float = .8
    max_range_m: float = 2.5        # a box that reads farther than this is not taken (too small to be the target followed)
    gate: float = .30               # a box this far (frame widths) from the last one is another object
    size_gate: float = 1.25         # nor one this many times taller or shorter than the last one (the sheet around a print)
    min_conf: float = .30
    hold_framing: bool = True       # keep the target at the image height it had when tracking began (False: image center)
    frame_limit_deg: float = 10.    # but no farther than this from the image center
    # Lost target.
    coast_s: float = .6
    turn_s: float = 2.5
    turn_rate_dps: float = 25.
    edge_x: float = .25             # turn after a loss only if the last box was this far from the image center line,
    turn_error_deg: float = 15.     # or the predicted target this far off the heading; else hold still and wait
    lost_s: float = 8.
    # Limits.
    stop_m: float = .50             # no forward speed at this clearance; backing away inside it
    brake_gain: float = 1.2         # forward speed allowed per metre of clearance beyond stop_m
    retreat_ms: float = .15
    min_height_m: float = .60
    max_height_m: float = 1.90
    leash_m: float = 1.5            # modelled travel from the tracking start; beyond it only moves back toward it
    # The state height is the distance to what is under the aircraft (December 7: 171 to 88 cm over something on the floor).
    # December 10 (runs/demo-03, nothing on the floor): at the up/down cap the aircraft moved at 27 cm/s where
    # the model has 20, and the reading itself steps by 5 cm; 8 cm and 0.10 m/s took that for the floor seven
    # times and left the height 9 cm above the reading. With these two values: none in that flight, in
    # runs/demo-01 and in runs/track-06, and still ten over the real things of runs/track-05 (20 to 60 cm).
    height_slack_ms: float = .15    # the reading may run away from the modelled climb at this speed and is followed;
    height_jump_m: float = .15      # once it is this far off, the floor changed: the height goes on from the model
    tof_fresh_s: float = .6


def flat_factor(config, box):
    """What the range from the height of this box has to be multiplied by because the target is
    an upright flat print: high in the image of the tilted camera it is seen square on and
    reads up to 10% near, low in the image it is seen from above and reads far. 1 for a box
    of that height at the image center, where `size_k` is defined."""
    if not config.flat_target:
        return 1.
    cy, h = box[1], max(box[3], .02)
    half, tilt = math.tan(math.radians(config.vfov_deg)/2), math.radians(config.tilt_deg)
    top, bottom = (math.atan(2*(v-.5)*half)+tilt for v in (cy-h/2, cy+h/2))    # below the horizontal
    a = math.atan(h*half)
    return (math.tan(tilt+a)-math.tan(tilt-a))/max(math.tan(bottom)-math.tan(top), 1e-6)


def box_offset(config, box):
    """(depth, metres right of the optical axis, radians below it) of a box (cx, cy, w, h, ...)."""
    cx, cy, _, h = box[:4]
    depth = config.size_k/max(h, .02)*flat_factor(config, box)
    return (depth, depth*2*(cx-.5)*math.tan(math.radians(config.hfov_deg)/2),
            math.atan(2*(cy-.5)*math.tan(math.radians(config.vfov_deg)/2)))


class AlphaBeta:
    """Position and velocity of one coordinate from irregularly timed measurements."""

    def __init__(self, alpha, beta, v_max, gap_s=1.):
        self.alpha, self.beta, self.v_max, self.gap_s = alpha, beta, v_max, gap_s
        self.x = self.t = None
        self.v = 0.

    def update(self, z, t):
        if self.t is None or t-self.t > self.gap_s:
            self.x, self.v, self.t = z, 0., t           # first sight, or seen again: no velocity yet
            return
        dt = t-self.t
        if dt < 1e-3:
            return
        residual = z-(self.x+self.v*dt)
        self.x += self.v*dt+self.alpha*residual
        self.v = clamp(self.v+self.beta*residual/dt, -self.v_max, self.v_max)
        self.t = t

    def at(self, t, horizon=1.):
        return self.x+self.v*clamp(t-self.t, 0., horizon)


class TrackController:
    """One target: feed detections with `detect`, call `step` every tick for the rc command."""

    def __init__(self, config, now, yaw_deg, height_m, normal_deg=None):
        """normal_deg: the state yaw at which the aircraft faces the wall normal (from the approach)."""
        c = self.c = config
        if c.follow not in ("strafe", "yaw"):
            raise ValueError("follow is strafe or yaw")
        self.tn = AlphaBeta(*c.depth_ab, c.max_speed_ms)
        self.tl = AlphaBeta(*c.side_ab, c.max_speed_ms)
        self.tz = AlphaBeta(*c.height_ab, c.max_speed_ms)
        self.now, self.last_yaw, self.z = now, yaw_deg, height_m
        self.yaw = 0. if None in (normal_deg, yaw_deg) else wrap(yaw_deg-normal_deg)   # heading, clockwise from n
        self.raw, self.floor, self.floor_jumps = height_m, 0., 0   # the height reading; what was taken off it as floor
        self.pn = self.pl = self.vf = self.vr = 0.          # own place and body velocity, modelled
        self.ego = deque([(now, self.yaw, height_m, 0., 0.)], maxlen=200)   # (time, yaw, height, pn, pl)
        self.vz = self.wr = 0.
        self.sent = (0, 0, 0, 0)
        self.past = deque([(now, self.sent)], maxlen=160)    # (time, command): the aircraft acts on a command late
        self.seen_at = self.first_seen = self.box = self.depth = None
        self.detections = self.rejected = 0
        self.turn_sign, self.mode = 0., "wait"
        self.below, self.frame = [], 0.                      # first vertical image angles; the angle that is held

    # -- measurements ------------------------------------------------------------------
    def _ego_at(self, t):
        """(yaw, height, pn, pl) at time t, interpolated from the tick history."""
        rows = self.ego
        if t <= rows[0][0]:
            return rows[0][1:]
        for k in range(len(rows)-1, 0, -1):
            if rows[k-1][0] <= t:
                (t0, *a), (t1, *b) = rows[k-1], rows[k]
                f = clamp((t-t0)/max(1e-6, t1-t0), 0., 1.)
                return tuple(u+(v-u)*f for u, v in zip(a, b))
        return rows[-1][1:]

    def _acting(self, t):
        """The command the aircraft is acting on at time t: the newest one sent by then."""
        for when, command in reversed(self.past):
            if when <= t:
                return command
        return (0, 0, 0, 0)

    def _ahead(self, now):
        """(yaw, n, l, height, forward speed, right speed) where the aircraft comes to rest if the
        command sent now is zero: it acts on the commands already sent for `delay_s` more, and
        then its speed dies away with the lag. Without this the controller answers an error
        again and again before its first answer shows, and with 0.7 s between a command and most
        of its effect it swings past the target."""
        c = self.c
        yaw, pn, pl, z, vf, vr, vz, wr = self.yaw, self.pn, self.pl, self.z, self.vf, self.vr, self.vz, self.wr
        if not c.own_ahead:
            return yaw, pn, pl, z, vf, vr
        start = now-c.delay_s
        parts = [(start, self._acting(start))]+[(when, command) for when, command in self.past if when > start]
        for k, (begin, command) in enumerate(parts):
            d = (parts[k+1][0] if k+1 < len(parts) else now)-begin
            if d <= 0:
                continue
            keep = math.exp(-d/c.lag_s)

            def run(v, goal):                       # speed at the end of the part, distance over it
                return goal+(v-goal)*keep, goal*d+(v-goal)*c.lag_s*(1-keep)
            vf, forward = run(vf, command[1]*c.move_ms_per_unit)
            vr, right = run(vr, command[0]*c.strafe_ms_per_unit)
            vz, up = run(vz, command[2]*c.climb_ms_per_unit)
            wr, turn = run(wr, command[3]*c.yaw_dps_per_unit)
            cos, sin = math.cos(math.radians(yaw+turn/2)), math.sin(math.radians(yaw+turn/2))
            pn, pl, z, yaw = pn+forward*cos-right*sin, pl+forward*sin+right*cos, z+up, yaw+turn
        cos, sin = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        return (yaw+wr*c.lag_s, pn+(vf*cos-vr*sin)*c.lag_s, pl+(vf*sin+vr*cos)*c.lag_s, z+vz*c.lag_s, vf, vr)

    def detect(self, received_at, boxes):
        """boxes: (cx, cy, w, h, confidence) of the target label in one frame that reached
        the detector at `received_at` (before inference). Returns the box used, or None."""
        c = self.c
        boxes = [b for b in boxes if b[4] >= c.min_conf]
        # Of two boxes one around the other, the inner one is the object (see below: the sheet).
        boxes = [b for b in boxes if not any(
            b[3] > c.size_gate*o[3] and abs(o[0]-b[0]) < b[2]/2 and abs(o[1]-b[1]) < b[3]/2 for o in boxes)]
        if not boxes:
            return None

        def cut(b):                                               # cut at the top or bottom: the height reads short
            return b[1]-b[3]/2 < .03 or b[1]+b[3]/2 > .97
        fresh = self.seen_at is None or received_at-self.seen_at >= 1.
        if self.seen_at is not None:
            # The same object is about as tall as the last box and, for a second, near it. On
            # December 3 YOLO11s also boxed the whole sheet around the cup print as a cup (1.8 times
            # as tall, confidence 0.3-0.7) at the same place; taking it reads the range as half.
            # The range cannot change that fast: the bound widens by 0.4 per second unseen.
            gap = received_at-self.seen_at
            bound = c.size_gate+.4*gap
            boxes = [b for b in boxes if (gap >= 1. or math.hypot(b[0]-self.box[0], b[1]-self.box[1]) <= c.gate)
                     and (cut(b) or cut(self.box) or 1/bound <= b[3]/self.box[3] <= bound)]
        else:                                                     # the first box: one near the distance held, if any
            boxes = [b for b in boxes if 1/1.6 <= box_offset(c, b)[0]/c.distance_m <= 1.6] or boxes
        if not boxes:
            self.rejected += 1
            return None
        box = max(boxes, key=lambda b: b[4])
        t = received_at-c.latency_s
        yaw, z, pn, pl = self._ego_at(t)
        depth, side, below = box_offset(c, box)
        if depth > c.max_range_m:                                 # too small to be the target that was followed
            self.rejected += 1
            return None
        cos, sin = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        whole = not cut(box) or self.depth is None
        if not whole:
            # The height says nothing about the range now. Keep the range of the estimate, not the
            # last reading (that one would carry the target forward with the aircraft), and let
            # the estimate stand still along n.
            held = (self.tn.at(t)-pn)*cos+(self.tl.at(t)-pl)*sin
            held = held if held > .1 else self.depth
            side *= held/depth
            depth = held
            self.tn.v *= .8
        elif len(self.below) < 5:                                 # the framing of the first whole boxes is the one held
            self.below.append(below)
            limit = math.radians(c.frame_limit_deg)
            self.frame = clamp(sorted(self.below)[len(self.below)//2], -limit, limit) if c.hold_framing else 0.
        self.depth = depth
        if whole:
            self.tn.update(pn+depth*cos-side*sin, t)
        self.tl.update(pl+depth*sin+side*cos, t)
        self.tz.update(z-depth*math.tan(math.radians(c.tilt_deg)+below), t)
        if fresh:
            self.first_seen = received_at
        self.seen_at, self.box = received_at, box
        self.detections += 1
        return box

    # -- one tick ------------------------------------------------------------------------
    def step(self, now, yaw_deg, height_m, tof=None, tof_age=None):
        """The rc command for this tick and what it was based on.

        yaw_deg, height_m: the state stream now (None keeps the last value). tof: forward ToF in
        metres with its age in seconds, or None.
        """
        c = self.c
        dt = clamp(now-self.now, 0., .25)
        self.now = now
        if yaw_deg is not None:
            self.yaw += wrap(yaw_deg-self.last_yaw)
            self.last_yaw = yaw_deg
        # Height: the modelled climb, pulled to the reading no faster than `height_slack_ms`. A
        # reading that is `height_jump_m` off is the floor: an object passed under the aircraft.
        # December 7: the reading fell by up to 60 cm in 0.25 s, the target's height went with it,
        # and the up/down command stayed at its cap.
        if height_m is not None:
            self.raw = height_m
        z = self.z+self.vz*dt
        off = self.raw+self.floor-z
        if abs(off) > c.height_jump_m:
            self.floor -= off
            self.floor_jumps += 1
            off = 0.
        self.z = z+clamp(off, -c.height_slack_ms*dt, c.height_slack_ms*dt)
        # The aircraft's own velocity and place, from what was commanded: it acts on a command
        # `delay_s` late and then follows it with the lag.
        acting = self._acting(now-c.delay_s)
        k = min(1., dt/c.lag_s)
        self.vf += (acting[1]*c.move_ms_per_unit-self.vf)*k
        self.vr += (acting[0]*c.strafe_ms_per_unit-self.vr)*k
        self.vz += (acting[2]*c.climb_ms_per_unit-self.vz)*k
        self.wr += (acting[3]*c.yaw_dps_per_unit-self.wr)*k        # only for _ahead: the yaw itself is read from the state
        cos, sin = math.cos(math.radians(self.yaw)), math.sin(math.radians(self.yaw))
        own_n, own_l = self.vf*cos-self.vr*sin, self.vf*sin+self.vr*cos
        self.pn += own_n*dt
        self.pl += own_l*dt
        self.ego.append((now, self.yaw, self.z, self.pn, self.pl))

        age = math.inf if self.seen_at is None else now-self.seen_at
        yaw_rate = vn = vl = climb = 0.
        rng = None
        info = dict(age=None if self.seen_at is None else round(age, 2))
        if age <= c.coast_s:
            self.mode = "track"
            # The target when this command has had its effect (after the delay and the lag), against
            # the place where the aircraft comes to rest without it.
            reach = c.delay_s+c.lag_s if c.own_ahead else 0.
            yaw_a, pn_a, pl_a, z_a, vf_a, vr_a = self._ahead(now)
            ahead, horizon = now+reach+c.lead_s, c.latency_s+c.coast_s+reach+c.lead_s+.3
            dn, dl = self.tn.at(ahead, horizon)-pn_a, self.tl.at(ahead, horizon)-pl_a
            target_z = self.tz.at(ahead, horizon)
            rng = max(math.hypot(dn, dl), .05)
            bearing = math.degrees(math.atan2(dl, dn))             # of the target, clockwise from n
            error = wrap(bearing-yaw_a)
            cos_a, sin_a = math.cos(math.radians(yaw_a)), math.sin(math.radians(yaw_a))
            own_n, own_l = vf_a*cos_a-vr_a*sin_a, vf_a*sin_a+vr_a*cos_a
            ff = c.feed_forward if now-self.first_seen > .4 else 0.     # no velocity from the first frames
            if c.follow == "strafe":
                gn, gl = dn-c.distance_m, dl
            else:
                gn, gl = dn*(1-c.distance_m/rng), dl*(1-c.distance_m/rng)
            vn = c.position_gain*gn+ff*self.tn.v
            vl = c.position_gain*gl+ff*self.tl.v
            # How fast the target will swing across the view, given the aircraft's own motion.
            rate = math.degrees(((self.tl.v-own_l)*dn-(self.tn.v-own_n)*dl)/max(rng, .3)**2)
            if c.follow == "strafe" and c.square:
                # The heading of n, or as near to it as keeps the target `view_deg` from the center line.
                goal = clamp(0., bearing-c.view_deg, bearing+c.view_deg)
                yaw_rate = c.yaw_gain*wrap(goal-yaw_a)+(ff*rate if goal else 0.)
            else:
                yaw_rate = c.yaw_gain*error+ff*rate
            level = target_z+rng*math.tan(math.radians(c.tilt_deg)+self.frame)   # height that keeps the framing
            climb = c.height_gain*(level-z_a)+ff*self.tz.v
            # Where to look if it is lost now: only for a target that was leaving the view. One lost
            # in the middle of the image has not gone anywhere (December 3: a 0.6 s gap in the
            # detections of a still target turned the aircraft 24 degrees away from it).
            side = 0. if self.box is None else self.box[0]-.5
            self.turn_sign = (math.copysign(1., side) if abs(side) > c.edge_x
                              else math.copysign(1., error) if abs(error) > c.turn_error_deg else 0.)
            info.update(bearing_error=round(error, 2), range_m=round(rng, 3), target_z=round(target_z, 3),
                        target=(round(dn+pn_a, 3), round(dl+pl_a, 3)),
                        target_v=(round(self.tn.v, 3), round(self.tl.v, 3), round(self.tz.v, 3)))
        elif age <= c.coast_s+c.turn_s:
            self.mode = "turn" if self.turn_sign else "hold"
            yaw_rate = self.turn_sign*c.turn_rate_dps
        else:
            self.mode = "hover" if self.seen_at is not None else "wait"

        # Limits, on the body velocity that will be commanded.
        forward, right = vn*cos+vl*sin, -vn*sin+vl*cos
        if c.follow == "yaw":
            right = 0.
            if self.mode == "track" and forward > 0:
                forward *= clamp(1.5-abs(info["bearing_error"])/20., 0., 1.)    # close in only on a centered target
        fresh = tof is not None and tof_age is not None and tof_age <= c.tof_fresh_s
        clear = min([v for v in (tof if fresh else None, rng) if v is not None], default=None)
        ceiling = (0. if clear is None else c.brake_gain*(clear-c.stop_m) if clear >= c.stop_m
                   else -c.retreat_ms-c.brake_gain*(c.stop_m-clear))        # the deeper inside, the faster away
        forward = min(forward, ceiling)
        top, low, wide = c.max_forward*c.move_ms_per_unit, c.max_back*c.move_ms_per_unit, c.max_strafe*c.strafe_ms_per_unit
        forward, right = clamp(forward, -low, top), clamp(right, -wide, wide)
        # The leash, in the frame of the tracking start and after the caps (a per-channel cap turns the
        # velocity, and would turn it outward again): beyond it nothing outward, and a pull back in.
        # Only the clearance limit above may override it, by reducing the forward speed.
        away = math.hypot(self.pn, self.pl)
        if away > c.leash_m:
            un, ul = self.pn/away, self.pl/away
            uf, ur = un*cos+ul*sin, -un*sin+ul*cos                  # the outward direction in body axes
            if c.follow == "yaw":
                forward = 0. if forward*uf > 0 else forward
            else:
                excess = forward*uf+right*ur+c.brake_gain*(away-c.leash_m)
                if excess > 0:
                    forward, right = forward-excess*uf, right-excess*ur
                    scale = min(1., top/max(forward, 1e-9), low/max(-forward, 1e-9), wide/max(abs(right), 1e-9))
                    forward, right = min(forward*scale, ceiling), right*scale
        # Both heights count: the reading is the room under the aircraft, the other one the room above.
        under, above = min(self.z, self.raw), max(self.z, self.raw)
        climb = clamp(climb, -c.brake_gain*max(0., under-c.min_height_m), c.brake_gain*max(0., c.max_height_m-above))

        want = (clamp(right/c.strafe_ms_per_unit, -c.max_strafe, c.max_strafe),
                clamp(forward/c.move_ms_per_unit, -c.max_back, c.max_forward),
                clamp(climb/c.climb_ms_per_unit, -c.max_vertical, c.max_vertical),
                clamp(yaw_rate/c.yaw_dps_per_unit, -c.max_yaw, c.max_yaw))
        step = c.slew_per_s*max(dt, .02)
        self.sent = tuple(int(round(clamp(w, s-step, s+step))) for w, s in zip(want, self.sent))
        self.past.append((now, self.sent))
        info.update(mode=self.mode, clear=None if clear is None else round(clear, 3), away=round(away, 2),
                    own=(round(self.pn, 3), round(self.pl, 3)), heading=round(self.yaw, 1), own_z=round(self.z, 3),
                    floor=round(self.floor, 2))
        return self.sent, info


class Probe:
    """Small opposite pulses on each channel before tracking: sign and speed per unit.

    After `warm_s` of zero rc (the first rc after an SDK step command did nothing on December 3),
    each pulse holds one channel at `units` (up/down: 1.5 times that, it is the slowest channel)
    for `pulse_s`, then zero for `settle_s`; the change of the matching measurement over pulse
    and settle, divided by units x pulse_s, is the response.
    Yaw is measured by the state-stream yaw, up/down by the height, forward/back by the forward
    ToF (or, where a pulse carries the aircraft out of its 1.2 m, by the box height), and
    left/right by the sideways offset of the target in the image (the target must be still).
    The pulses of one axis are meant to cancel. The two yaw pulses did not in any flight so far
    (the first turned less; the aircraft was left 3, 5 and 9 degrees off the heading it arrived
    with), so after them, and again at the end, the probe turns back to `normal_deg` by the
    state yaw: the heading of the wall normal, or the heading at its own first tick.
    `step` returns the rc tuple, or None when done; then `result`
    holds the measured values (the mean of the two pulses; it reads low by what the aircraft
    has not yet delivered when the settle time ends). A channel whose two pulses disagree (one
    not positive, or more than five times the other) has no result, nor has left/right when
    the target moved more than 10 cm sideways within one pulse of another channel; `notes` says
    so and tracking keeps the configured value. `failed` names a channel that moved against its command
    (`why` "sign_mismatch") or more than three times the nominal response in one pulse
    ("response_too_strong", checked after every pulse, so the probe stops there).
    """
    PLAN = (("yaw", 3, 1), ("yaw", 3, -1), ("move", 1, -1), ("move", 1, 1), ("climb", 2, 1), ("climb", 2, -1),
            ("strafe", 0, 1), ("strafe", 0, -1))        # backward before forward: away from the target first
    NOMINAL = dict(yaw=TrackConfig.yaw_dps_per_unit, climb=TrackConfig.climb_ms_per_unit,
                   move=TrackConfig.move_ms_per_unit, strafe=TrackConfig.strafe_ms_per_unit)
    FIELDS = dict(yaw="yaw_dps_per_unit", climb="climb_ms_per_unit", move="move_ms_per_unit",
                  strafe="strafe_ms_per_unit")
    CAPS = dict(yaw=("max_yaw",), climb=("max_vertical",), move=("max_forward", "max_back"), strafe=("max_strafe",))
    SCALE = dict(climb=1.5)

    ALIGN_DEG, ALIGN_HOLD_S, ALIGN_S, ALIGN_UNITS = 1.5, .6, 8., 6

    def __init__(self, units=20, pulse_s=.9, settle_s=1.8, warm_s=1., axes=("yaw", "climb", "move", "strafe"),
                 normal_deg=None):
        self.units, self.pulse_s, self.settle_s, self.warm_s = units, pulse_s, settle_s, warm_s
        self.normal, self.turning, self.turn_t0, self.steady = normal_deg, False, None, None
        self.plan = [p for p in self.PLAN if p[0] in axes]
        self.k, self.t0, self.start, self.start_alt, self.began = 0, None, None, None, None
        self.samples, self.result, self.failed, self.why, self.yaw, self.last_yaw = {}, {}, None, None, 0., None
        self.recent, self.place, self.moved, self.notes = deque(), None, False, []

    @property
    def seconds(self):
        """About: the pulses, and 3 s for turning back to the heading where yaw is probed."""
        return self.warm_s+len(self.plan)*(self.pulse_s+self.settle_s)+(3. if any(p[0] == "yaw" for p in self.plan) else 0.)

    def _align(self, now):
        """The rc that turns back to the heading `normal`, or None once it is held (or cannot be reached)."""
        if self.normal is None or self.last_yaw is None:
            return None
        error = wrap(self.normal-self.last_yaw)             # degrees still to turn, clockwise positive
        if self.turn_t0 is None:
            self.turn_t0, self.steady = now, None
        if abs(error) > self.ALIGN_DEG:
            self.steady = None
        elif self.steady is None:
            self.steady = now
        held = self.steady is not None and now-self.steady >= self.ALIGN_HOLD_S
        if held or now-self.turn_t0 > self.ALIGN_S:
            if not held:
                self.notes.append(f"heading not restored: {error:+.0f} degrees from the wall normal")
            self.turn_t0 = None
            return None
        if abs(error) <= self.ALIGN_DEG:
            return (0, 0, 0, 0)
        # Slowly: the turn goes on for 0.7 s after the command ends. Never below the units that
        # barely turn the aircraft.
        units = clamp(.8*error/self.NOMINAL["yaw"], -self.units, self.units)
        return (0, 0, 0, int(math.copysign(max(abs(round(units)), self.ALIGN_UNITS), error)))

    def step(self, now, yaw_deg, height_m, tof=None, side_m=None, depth_m=None):
        """side_m, depth_m: metres the target sits right of the optical axis and ahead of the lens
        (track.box_offset of a recent box), or None."""
        if yaw_deg is not None:
            self.yaw += 0. if self.last_yaw is None else wrap(yaw_deg-self.last_yaw)
            self.last_yaw = yaw_deg
            if self.normal is None:
                self.normal = yaw_deg
        if self.failed:
            return None
        if self.turning:
            command = self._align(now)
            if command is not None:
                return command
            self.turning = False
        if self.k >= len(self.plan):
            return None
        if self.began is None:
            self.began = now
        if now-self.began < self.warm_s:
            return (0, 0, 0, 0)         # December 3: the first pulse after an SDK step command did nothing
        axis, channel, sign = self.plan[self.k]
        units = int(self.units*self.SCALE.get(axis, 1.))
        # Every measurement is the median of the last 0.35 s: one box is too noisy for an 18 cm move.
        # `fixed`: the target's sideways place with the aircraft's own turning taken out.
        self.recent.append((now, dict(yaw=self.yaw, climb=height_m, move=None if tof is None else -tof,
                                      strafe=None if side_m is None else -side_m,
                                      depth=None if depth_m is None else -depth_m,
                                      fixed=None if None in (side_m, depth_m)
                                      else side_m+depth_m*math.radians(self.yaw))))
        while self.recent[0][0] < now-.35:
            self.recent.popleft()

        def level(key):
            values = sorted(v[key] for _, v in self.recent if v[key] is not None)
            return None if len(values) < len(self.recent)/2 else values[len(values)//2]
        value, alt = level(axis), level("depth") if axis == "move" else None
        place = level("fixed")
        if self.t0 is None:
            self.t0, self.start, self.start_alt, self.place = now, value, alt, place
        if self.place is None:
            self.place = place
        elif axis != "strafe" and place is not None and abs(place-self.place) > .10:
            self.moved = True           # nothing was commanded sideways: the target moved, not the aircraft
        elapsed = now-self.t0
        if elapsed < self.pulse_s:
            rc = [0, 0, 0, 0]
            rc[channel] = sign*units
            return tuple(rc)
        if elapsed < self.pulse_s+self.settle_s:
            return (0, 0, 0, 0)
        if value is None or self.start is None:
            value, self.start = alt, self.start_alt
        if value is not None and self.start is not None:
            self.samples.setdefault(axis, []).append((value-self.start)/(sign*units*self.pulse_s))
            if self.samples[axis][-1] > 3*self.NOMINAL[axis]:
                self.result[axis] = round(self.samples[axis][-1], 5)
                self.failed, self.why = axis, "response_too_strong"
                return None
        self.k, self.t0 = self.k+1, None
        if self.k >= len(self.plan) or self.plan[self.k][0] != axis:
            self._finish(axis)
            self.turning = not self.failed and (axis == "yaw" or self.k >= len(self.plan))
        return None if self.failed or (self.k >= len(self.plan) and not self.turning) else (0, 0, 0, 0)

    def _finish(self, axis):
        values = self.samples.get(axis, [])
        if len(values) < 2:
            self.result[axis] = None                        # no measurement (ToF out of range, target unseen)
            return
        mean, nominal = sum(values)/len(values), self.NOMINAL[axis]
        self.result[axis] = round(mean, 5)
        # The mean, not one pulse: what a pulse has not delivered by the end of its settle time is
        # missing from its own sample and comes off the next one, which can then read near zero.
        if mean < -.25*nominal:
            self.failed, self.why = axis, "sign_mismatch"   # the aircraft moved against the command
        elif axis == "strafe" and self.moved:
            self.result[axis] = None
            self.notes.append("left/right not measured: the target moved during the probe")
        elif min(values) <= 0 or max(values) > 5*min(values):
            self.result[axis] = None    # December 3: yaw read 0.0 and 0.21 deg/s per unit; a steady turn gave 0.5
            self.notes.append(f"{axis} not measured: its two pulses disagree ({values[0]:.4f}, {values[1]:.4f})")

    def apply(self, config):
        """config with every response the probe measured within 0.3-3 times the nominal value
        (the December 3 flight's); a channel without a result keeps the value in `config`.

        Where the aircraft answers more strongly than nominal, the caps of that channel shrink by
        the same factor, so the fastest commanded speed stays what the caps mean at nominal.
        """
        new = {}
        for axis, v in self.result.items():
            if v is None or not .3*self.NOMINAL[axis] <= v <= 3*self.NOMINAL[axis]:
                continue
            new[self.FIELDS[axis]] = v
            if v > self.NOMINAL[axis]:
                new.update({cap: max(5, int(getattr(config, cap)*self.NOMINAL[axis]/v)) for cap in self.CAPS[axis]})
        return replace(config, **new)

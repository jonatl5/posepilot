"""One controller path for camera/file dry runs and future measured deployment."""
from dataclasses import asdict
import math
import numpy as np
from .core import (Config, FeatureBuilder, PID, Supervisor, latest, rc_channels, SCHEMA, CONTROL_CONTRACT,
                   CONTROL_V3)


class ArrivalMonitor:
    """Two-second measured centering/range hold; this is not a velocity estimate.

    control-v3: a hold in progress survives a measurement gap, a tick with a missing
    or stale detection or range, while the gap is shorter than frame_stale_s, because
    the command is already zero. Gap ticks are never arrival evidence: the arrival
    latches only on a tick inside the window, and a measured tick outside the window
    still resets the hold at once.
    """

    def __init__(self, config, behavior=None):
        self.c = config
        self.b = behavior or CONTROL_V3
        self.since = None
        self.last_in_window = None
        self.last_time = None
        self.arrived = False
        self.resets = 0   # Holds abandoned after at least one tick inside the window
        self.bridged = 0  # Gap ticks a hold survived

    def _clear(self):
        if self.since is not None:
            self.resets += 1
        self.since = self.last_in_window = None

    def reset(self, now):
        """A stop that is not a measurement gap ends the hold."""
        self._clear()
        self.last_time = now

    def update(self, observation, now):
        f, c = latest(observation), self.c
        contiguous = self.last_time is None or 0 <= now-self.last_time <= 2*c.dt+1e-6
        self.last_time = now
        if not contiguous:
            self._clear()
        finite = math.isfinite(now) and np.isfinite(f).all()
        measured = finite and f[8] > .5 and f[5] > .5 and f[9] < 1 and f[10] < 1
        in_window = (measured and f[6] > .5 and abs(f[0]) < c.arrival_x
                     and abs(f[4]*c.forward_range_max_m-c.stand_off_m) < c.arrival_range_m)
        if in_window:
            if self.since is None:
                self.since = now
            self.last_in_window = now
        elif (self.b.hold_bridges_gaps and finite and not measured and self.since is not None
              and now-self.last_in_window < c.frame_stale_s-1e-6):
            self.bridged += 1  # The command is zero during the hold; the gap is tolerated.
        else:
            self._clear()
        if in_window and now-self.since >= c.arrival_hold_s-1e-6:
            self.arrived = True
        return in_window, self.arrived


class ControlGate:
    """Identical post-policy supervision and arrival behavior in sim and replay."""

    def __init__(self, config=None, behavior=None):
        self.c = config or Config()
        self.b = behavior or CONTROL_V3
        self.supervisor = Supervisor(self.c, self.b)
        self.arrival = ArrivalMonitor(self.c, self.b)

    def apply(self, proposed, obs, now, ranging=None, **supervisor_flags):
        safe, reason = self.supervisor.apply(proposed, obs, **supervisor_flags)
        # A recently received close stock reply can veto motion, but cannot
        # authorize approach or arrival because its sample age is unknown.
        raw_close = (ranging is not None and ranging.source == "forward_ext_tof"
                     and ranging.status == "sample_age_unknown"
                     and ranging.distance_m is not None and math.isfinite(ranging.distance_m)
                     and 0 < ranging.distance_m <= self.c.minimum_m
                     and 0 <= now-ranging.timestamp <= self.c.range_stale_s)
        if raw_close:
            safe[:] = 0
            reason = "front_clearance_stop"
        if reason in ("tracking", "centering"):
            in_window, arrived = self.arrival.update(obs, now)
            if in_window or arrived:
                safe[:] = 0
                reason = "arrived" if arrived else "arrival_hold"
        elif reason in ("stale_or_missing_detection", "near_range_unavailable"):
            # A measurement gap: the monitor decides whether the zero-command hold survives.
            self.arrival.update(obs, now)
        else:
            self.arrival.reset(now)
        # Arrival is terminal until the operator starts a new approach.
        if self.arrival.arrived:
            safe[:] = 0
            reason = "arrived"
        self.supervisor.previous = safe.copy()
        return safe, reason


class ApproachPipeline:
    """Inputs are selected detections, in full-frame normalized coordinates."""

    def __init__(self, config=None, policy=None, gains=None, behavior=None):
        self.c = config or Config()
        self.b = behavior or CONTROL_V3
        self.policy = policy
        self.gains = gains
        self.reset()

    def reset(self):
        self.builder = FeatureBuilder(self.c)
        self.gate = ControlGate(self.c, self.b)
        self.supervisor, self.arrival = self.gate.supervisor, self.gate.arrival
        self.pid = PID(self.c, self.gains)
        self.previous = np.zeros(2, dtype=np.float32)

    def step(self, detection, ranging, now, **supervisor_flags):
        obs = self.builder.build(detection, ranging, now, self.previous)
        proposed = (self.pid.predict(obs) if self.policy is None
                    else self.policy.predict(obs, deterministic=True)[0])
        safe, reason = self.gate.apply(proposed, obs, now, ranging, **supervisor_flags)
        self.previous = safe.copy()
        return {"schema": SCHEMA, "control_contract": CONTROL_CONTRACT,
                "config": asdict(self.c), "mode": "dry_run",
                "controller": "PPO" if self.policy is not None else "PID "+self.pid.gains.label(),
                "pid_gains": None if self.policy is not None else asdict(self.pid.gains),
                "timestamp": now, "detection": asdict(detection) if detection else None,
                "forward_range": asdict(ranging) if ranging else None,
                "observation": obs.tolist(), "proposed_action": np.asarray(proposed).tolist(),
                "safe_action": safe.tolist(), "rc": rc_channels(safe, self.c),
                "supervisor": reason, "arrived": self.arrival.arrived, "sent_rc": False}

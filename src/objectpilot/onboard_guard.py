"""Laptop side of the controller's range guard (firmware/tof_guard).

With that firmware the expansion controller reads the forward range sensor about 45 times a
second and, when armed, requests braking locally. The laptop can then query status.
This module supplies command strings, reply parsers,
the bookkeeping across polls, the mapping from the planner's phase to the LED display, and a
bench tool that exercises all of it with the aircraft on the table.

The planner uses the standard "EXT tof?" interface. The guard provides the same reply and
additional telemetry through "EXT DIY". See firmware/tof_guard/README.md for the report's
board tests and the scope of the flight measurements.

    python -m objectpilot.onboard_guard words                  # the display codes
    python -m objectpilot.onboard_guard bench --seconds 30      # ground only: status at 10 Hz
    python -m objectpilot.onboard_guard bench --arm 0.30 0.40   # arm, wave a hand, watch it trip
"""
from dataclasses import dataclass
import argparse
import re
import sys
import time

from .core import RangeSample

STATUS_QUERY = "EXT DIY g?"
TRIP_QUERY = "EXT DIY trip?"
DEBUG_QUERY = "EXT DIY dbg?"
DISARM = "EXT DIY off"
ACKNOWLEDGE = "EXT DIY ack"
REPLY_PREFIX = "opg "
DEBUG_PREFIX = "opd "
FIRMWARE_NAME = "objectpilot-guard"

STATES = ("disarmed", "armed", "tripped", "fault")
CAUSES = ("none", "range", "sensor", "watchdog")
GLYPHS = {"idle": 0, "listen": 1, "search": 2, "approach": 3, "arrived": 4, "next": 5,
          "track": 6, "land": 7, "error": 8}
# Planner phase or tour stage -> (glyph, step light count). The approach phases light one
# more step each, so the row under the letter shows how far the approach has come.
PHASE_DISPLAY = {
    "search": ("search", 0), "survey": ("search", 1),
    "face": ("approach", 1), "sweep": ("approach", 2), "lateral": ("approach", 3),
    "center": ("approach", 4), "final": ("approach", 5), "verify": ("approach", 6),
    "close": ("approach", 7), "transit": ("next", 0), "track": ("track", 0),
    "level": ("approach", 4), "look": ("search", 2), "tour": ("next", 0),
    "land": ("land", 0), "abort": ("error", 0),
}
_GUARD_COMMAND = re.compile(r"EXT DIY (?:g\?|dbg\?|trip\?|off|ack|st [0-8](?: [0-8])?|arm [0-9]{3,4} [0-9]{3,4} [0-9]{1,4} [0-9]{1,4})")


def is_guard_command(command):
    """True for exactly the commands the guard firmware defines. None of them can move the
    aircraft: the firmware's only output to the flight controller is a brake."""
    if not _GUARD_COMMAND.fullmatch(command):
        return False
    if command.startswith("EXT DIY arm "):
        stop, clear, look, wd = map(int, command.split()[3:])
        return 150 <= stop < clear <= 1200 and stop <= 1000 and look <= 1000 and (wd == 0 or 300 <= wd <= 5000)
    return True


def arm_command(stop_m=.30, clear_m=.40, lookahead_s=.7, watchdog_s=0.):
    """Arm the guard. The limits are the firmware's own (op_guard.h, GuardConfig::ok); the
    defaults are its defaults: the guard's 0.30 m threshold, and a look-ahead equal to the
    aircraft's measured response (0.25 s delay + 0.45 s lag)."""
    stop, clear = round(stop_m*1000), round(clear_m*1000)
    look, watchdog = round(lookahead_s*1000), round(watchdog_s*1000)
    if not 150 <= stop <= 1000:
        raise ValueError("stop distance must be 0.15 to 1.00 m")
    if not stop < clear <= 1200:
        raise ValueError("clear distance must be above the stop distance and at most 1.20 m")
    if not 0 <= look <= 1000:
        raise ValueError("look-ahead must be 0 to 1 s")
    if watchdog and not 300 <= watchdog <= 5000:
        raise ValueError("watchdog must be 0 (off) or 0.3 to 5 s")
    return f"EXT DIY arm {stop} {clear} {look} {watchdog}"


def state_command(phase, step=None):
    """The display command for a planner phase, a tour stage or a glyph name."""
    glyph, default = PHASE_DISPLAY.get(phase, (phase, 0))
    if glyph not in GLYPHS:
        raise ValueError(f"no display for {phase!r}")
    step = default if step is None else int(step)
    if not 0 <= step <= 8:
        raise ValueError("step must be 0 to 8")
    return f"EXT DIY st {GLYPHS[glyph]} {step}"


@dataclass
class GuardStatus:
    sequence: int             # readings since the controller booted
    age_ms: int               # age of the newest reading when the reply was written
    range_m: float | None     # median of the last 0.2 s; None when no target was seen
    state: str                # disarmed, armed, tripped, fault
    cause: str                # of the last trip: none, range, sensor, watchdog
    trips: int                # trips since boot; it keeps counting after a release
    battery: int | None       # percent, None while unknown
    sampled_at: float         # laptop clock: request start minus the reading's age


def parse_status(reply, request_start):
    """A GuardStatus from "opg <sequence> <age_ms> <mm> <valid> <state> <cause> <trips> <battery>",
    or None when the reply is anything else."""
    match = re.fullmatch(r"\s*opg (\d{1,10}) (\d{1,10}) (\d{1,5}) ([01]) ([0-3]) ([0-3]) (\d{1,5}) (-1|\d{1,3})\s*", reply)
    if not match:
        return None
    sequence, age, mm, valid, state, cause, trips, battery = map(int, match.groups())
    if sequence >= 2**32 or age >= 2**32 or battery > 100 or trips >= 2**16 or mm >= 2**16:
        return None
    in_range = bool(valid) and 0 < mm < 8190
    return GuardStatus(sequence, age, mm/1000 if in_range else None, STATES[state], CAUSES[cause], trips,
                       None if battery < 0 else battery, request_start-age/1000)


def parse_debug(reply):
    """The sensor counters of "opd ...", or None."""
    match = re.fullmatch(r"\s*opd (\d+) (\d+) (\d+) (\d+) (\d+) (\d+) (\d+) (\d+)\s*", reply)
    if not match:
        return None
    keys = ("budget_us", "period_ms", "complete", "other", "last_status", "signal_fp97", "bus_errors", "init_error")
    out = dict(zip(keys, map(int, match.groups())))
    out["signal_mcps"] = out["signal_fp97"]/128
    return out


@dataclass(frozen=True)
class TripSnapshot:
    """Board clock and counts since the last arm. Repeated brakes are excluded."""
    now_ms: int
    sequence: int
    armed_ms: int
    first_ms: int
    first_mm: int
    range_trips: int
    other_trips: int


def parse_trip(reply):
    match = re.fullmatch(r"opt ([0-9]{1,10}(?: [0-9]{1,10}){6})", reply.strip())
    if not match:
        return None
    fields = list(map(int, match[1].split()))
    if max(fields[:4]) >= 2**32 or max(fields[4:]) >= 2**16:
        return None
    t = TripSnapshot(*fields)
    if t.range_trips:
        if not 0 < t.first_mm < 8190 or (t.first_ms-t.armed_ms) % 2**32 > (t.now_ms-t.armed_ms) % 2**32:
            return None
    elif t.first_ms or t.first_mm:
        return None
    return t


def matches_guard_reply(command, reply):
    """Discard late acknowledgements, diagnostics and replies to different queries."""
    if command == STATUS_QUERY:
        return parse_status(reply, 0.) is not None
    if command == DEBUG_QUERY:
        return parse_debug(reply) is not None
    if command == TRIP_QUERY:
        return parse_trip(reply) is not None
    return is_guard_command(command) and reply in ("opg ok", "opg error")


class GuardMonitor:
    """What changed between two status replies.

    update() returns the events since the previous reply: "trip" (the trip counter moved, even
    if the guard has released again), "fault", "restart" (the reading counter went backwards:
    the controller rebooted and is disarmed) and "stale" (the same reading as last time, older
    than stale_ms: the sensor task has stopped). sample() is the reply as a RangeSample whose
    time is when the sensor measured, not when the reply arrived.
    """

    def __init__(self, stale_ms=250):
        self.stale_ms, self.previous = stale_ms, None

    def update(self, status):
        events, before = [], self.previous
        if before is not None:
            backwards = (status.sequence-before.sequence) % 2**32 >= 2**31
            delta = (status.trips-before.trips) % 2**16
            if backwards or delta >= 2**15:
                events.append("restart")
            elif delta:
                events.append("trip")
            if status.state == "fault" and before.state != "fault":
                events.append("fault")
        elif status.state in ("tripped", "fault"):
            events.append("trip" if status.state == "tripped" else "fault")
        if status.age_ms > self.stale_ms and (before is None or status.sequence == before.sequence):
            events.append("stale")
        self.previous = status
        return events

    def sample(self, status, repeated=False):
        if status.age_ms > self.stale_ms:
            return RangeSample(None, status.sampled_at, "forward_guard", "stale", status.sequence)
        if repeated:
            return RangeSample(None, status.sampled_at, "forward_guard", "repeated", status.sequence)
        if status.range_m is None:
            return RangeSample(None, status.sampled_at, "forward_guard", "out_of_range", status.sequence)
        return RangeSample(status.range_m, status.sampled_at, "forward_guard", "ok", status.sequence)


class GuardSession:
    """The guard over a link with request(command, timeout) -> (reply, start, end).

    show() sends a display command only when the phase changes, so it can be called on every
    planner decision. poll() returns (GuardStatus or None, events).
    """

    def __init__(self, link, timeout=.4):
        self.link, self.timeout, self.monitor, self.shown = link, timeout, GuardMonitor(), None

    def _ok(self, command):
        reply, _, _ = self.link.request(command, self.timeout)
        if reply.strip() != "opg ok":
            raise RuntimeError(f"{command}: {reply}")

    def firmware(self):
        reply, _, _ = self.link.request("EXT version?", self.timeout)
        return reply.strip()

    def present(self):
        return FIRMWARE_NAME in self.firmware()

    def arm(self, stop_m=.30, clear_m=.40, lookahead_s=.7, watchdog_s=0.):
        self._ok(arm_command(stop_m, clear_m, lookahead_s, watchdog_s))

    def disarm(self):
        self._ok(DISARM)

    def acknowledge(self):
        self._ok(ACKNOWLEDGE)

    def show(self, phase, step=None):
        command = state_command(phase, step)
        if command != self.shown:
            self._ok(command)
            self.shown = command

    def poll(self):
        reply, start, _ = self.link.request(STATUS_QUERY, self.timeout)
        status = parse_status(reply, start)
        if status is None:
            return None, ["malformed"]
        return status, self.monitor.update(status)

    def trip(self):
        reply, _, _ = self.link.request(TRIP_QUERY, self.timeout)
        snapshot = parse_trip(reply)
        if snapshot is None:
            raise RuntimeError(f"invalid trip snapshot: {reply}")
        return snapshot

    def debug(self):
        reply, _, _ = self.link.request(DEBUG_QUERY, self.timeout)
        return parse_debug(reply)


def bench(link, seconds, arm=None, echo=print):
    """Ground-only check of a flashed controller: identity, sensor counters, then status at
    10 Hz. Returns a summary dict; the aircraft must stay on the table."""
    session = GuardSession(link)
    version = session.firmware()
    echo(f"controller: {version}")
    if FIRMWARE_NAME not in version:
        echo("this controller does not run the guard firmware; nothing else is sent")
        return dict(firmware=version, present=False)
    echo(f"sensor: {session.debug()}")
    rows, start = [], time.monotonic()
    try:
        if arm:
            session.arm(*arm)
            echo(f"armed: stop {arm[0]:.2f} m, clear {arm[1]:.2f} m")
        while time.monotonic()-start < seconds:
            tick = time.monotonic()
            status, events = session.poll()
            if status:
                rows.append(status)
                shown = "-" if status.range_m is None else f"{status.range_m:.3f} m"
                echo(f"{tick-start:6.2f} s  seq {status.sequence:>7}  age {status.age_ms:>3} ms  {shown:>8}  "
                     f"{status.state:<8} trips {status.trips}  battery {status.battery}  {' '.join(events)}")
            time.sleep(max(0., .1-(time.monotonic()-tick)))
    finally:
        if arm:
            session.disarm()
    fresh = sum(1 for a, b in zip(rows, rows[1:]) if b.sequence != a.sequence)
    span = rows[-1].sampled_at-rows[0].sampled_at if len(rows) > 1 else 0.
    readings = (rows[-1].sequence-rows[0].sequence) % 2**32 if len(rows) > 1 else 0
    restarted = any((b.sequence-a.sequence) % 2**32 >= 2**31 for a, b in zip(rows, rows[1:]))
    summary = dict(firmware=version, present=True, polls=len(rows), fresh_polls=fresh,
                   readings_per_s=round(readings/span, 1) if span > 0 and not restarted else None,
                   max_age_ms=max((r.age_ms for r in rows), default=None),
                   trips=(rows[-1].trips-rows[0].trips) % 2**16 if rows and not restarted else None, sensor=session.debug())
    echo(f"summary: {summary}")
    return summary


def main(argv=None):
    parser = argparse.ArgumentParser(description="Bench tool for the controller's range guard (never flies)")
    sub = parser.add_subparsers(dest="mode", required=True)
    sub.add_parser("words", help="print the display codes per planner phase")
    run = sub.add_parser("bench", help="identity, sensor counters and status at 10 Hz, on the ground")
    run.add_argument("--host", default="192.168.10.1")
    run.add_argument("--seconds", type=float, default=20.)
    run.add_argument("--arm", type=float, nargs=2, metavar=("STOP_M", "CLEAR_M"),
                     help="arm the guard for the run (it can only brake; the motors stay off)")
    a = parser.parse_args(argv)
    if a.mode == "words":
        for phase, (glyph, step) in PHASE_DISPLAY.items():
            print(f"{phase:<8} -> {glyph:<8} step {step}   {state_command(phase)}")
        return 0
    from .ground_link import GroundLink
    link = GroundLink(a.host)
    try:
        link.connect(range_mode="none", video=False)
        summary = bench(link, a.seconds, tuple(a.arm) if a.arm else None)
    finally:
        link.close()
    return 0 if summary.get("present") else 1


if __name__ == "__main__":
    sys.exit(main())

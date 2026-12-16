"""Laptop side of the controller's range guard: commands, replies, bookkeeping, links."""
import pytest

from objectpilot import onboard_guard as og
from objectpilot.ground_link import GroundLink
from objectpilot.step_flight import FlightPlan, FlightSession, permitted_flight
from objectpilot.track_flight import permitted_track


def test_commands_match_the_firmware_grammar():
    assert og.arm_command() == "EXT DIY arm 300 400 700 0"
    assert og.arm_command(.35, .45, 0., 1.) == "EXT DIY arm 350 450 0 1000"
    assert og.state_command("track") == "EXT DIY st 6 0"
    assert og.state_command("final") == "EXT DIY st 3 5"
    assert og.state_command("approach", 2) == "EXT DIY st 3 2"
    for command in (og.STATUS_QUERY, og.TRIP_QUERY, og.DEBUG_QUERY, og.DISARM, og.ACKNOWLEDGE, og.arm_command(),
                    *(og.state_command(p) for p in og.PHASE_DISPLAY)):
        assert og.is_guard_command(command), command
    # The firmware refuses these too (host_test protocol_commands).
    for bad in ((.10, .45), (.35, .35), (.45, .35), (.35, 1.3)):
        with pytest.raises(ValueError):
            og.arm_command(*bad)
    with pytest.raises(ValueError):
        og.arm_command(lookahead_s=2.)
    with pytest.raises(ValueError):
        og.arm_command(watchdog_s=.1)
    with pytest.raises(ValueError):
        og.state_command("takeoff")
    with pytest.raises(ValueError):
        og.state_command("track", 9)


def test_no_guard_command_can_be_a_flight_command():
    for bad in ("EXT DIY takeoff", "EXT DIY rc 0 50 0 0", "EXT DIY st 9", "EXT DIY arm 350 450 300",
                "EXT DIY g? x", "EXT DIY arm 350 450 300 0 0", "DIY g?", "EXT DIY g?\nland", "EXT mled g rr"):
        assert not og.is_guard_command(bad), bad


def test_links_permit_the_guard_commands_and_nothing_new():
    link = GroundLink.__new__(GroundLink)          # no socket: only the allowlist is used
    for command in (og.STATUS_QUERY, og.TRIP_QUERY, og.DEBUG_QUERY, og.arm_command(), og.DISARM, og.ACKNOWLEDGE,
                    og.state_command("search")):
        assert link.permitted(command)
        assert permitted_flight(command)
        assert permitted_track(command)
    for command in ("EXT DIY takeoff", "takeoff", "forward 50", "rc 0 20 0 0", "EXT led 255 0 0"):
        assert not link.permitted(command)
    assert not permitted_flight("EXT DIY forward 50")


def test_status_replies_as_the_firmware_formats_them():
    # The lines of host_test/test_main.cpp, protocol_replies.
    s = og.parse_status("opg 1234 12 532 1 1 0 0 87", 100.)
    assert (s.sequence, s.age_ms, s.range_m, s.state, s.cause, s.trips, s.battery) == \
        (1234, 12, .532, "armed", "none", 0, 87)
    assert s.sampled_at == pytest.approx(99.988)
    s = og.parse_status("opg 4000000000 3 0 0 2 1 2 -1", 5.)
    assert (s.sequence, s.range_m, s.state, s.cause, s.trips, s.battery) == \
        (4000000000, None, "tripped", "range", 2, None)
    assert og.parse_status("opg 7 3 8190 1 1 0 0 50", 0.).range_m is None       # the sensor's "nothing"
    d = og.parse_debug("opd 20000 21 4410 37 11 512 0 0")
    assert d["budget_us"] == 20000 and d["period_ms"] == 21 and d["complete"] == 4410
    assert d["last_status"] == 11 and d["signal_mcps"] == 4.0
    for bad in ("tof 532", "opg ok", "opg error", "opg 1 2 3", "opg 1 2 3 2 1 0 0 50", "opg 1 2 3 1 4 0 0 50",
                "opg 1 2 3 1 1 0 0 101", "opg -1 2 3 1 1 0 0 50", "opg 1 2 3 1 1 0 0 50 extra",
                "opg 99999999999 2 3 1 1 0 0 50", "ok", ""):
        assert og.parse_status(bad, 0.) is None, bad
    assert og.parse_debug("opg 1 2 3 1 1 0 0 50") is None


def status(sequence, state="armed", trips=0, age=10, mm=600, cause="none"):
    line = f"opg {sequence} {age} {mm} {1 if mm else 0} {og.STATES.index(state)} {og.CAUSES.index(cause)} {trips} 80"
    return og.parse_status(line, 10.)


def test_monitor_reports_trips_faults_restarts_and_stale_readings():
    m = og.GuardMonitor()
    assert m.update(status(100)) == []
    assert m.update(status(104)) == []
    assert m.update(status(109, "tripped", 1, mm=320, cause="range")) == ["trip"]
    assert m.update(status(113, "tripped", 1, mm=330, cause="range")) == []          # told once
    # A trip that came and went between two polls still shows in the counter.
    assert m.update(status(160, "armed", 2, cause="range")) == ["trip"]
    assert m.update(status(164, "fault", 3, age=400, cause="sensor")) == ["trip", "fault"]
    assert m.update(status(164, "fault", 3, age=500, cause="sensor")) == ["stale"]
    assert m.update(status(3, "disarmed", 0)) == ["restart"]                         # the controller rebooted
    first = og.GuardMonitor()
    assert first.update(status(5, "tripped", 1, mm=300, cause="range")) == ["trip"]
    wrap = og.GuardMonitor()
    wrap.update(status(2**32-2))
    assert wrap.update(status(3)) == []                                              # counter wrap is not a restart


def test_monitor_samples_carry_the_measurement_time():
    m = og.GuardMonitor()
    s = status(50, age=30, mm=742)
    sample = m.sample(s)
    assert (sample.distance_m, sample.status, sample.source, sample.sequence) == (.742, "ok", "forward_guard", 50)
    assert sample.timestamp == pytest.approx(10.-.030)
    assert m.sample(s, repeated=True).distance_m is None
    assert m.sample(status(51, mm=0)).status == "out_of_range"
    assert m.sample(status(52, age=900)).status == "stale"


class FakeLink:
    """request() of a link, answered the way the firmware answers."""

    def __init__(self):
        self.sent, self.sequence, self.state, self.trips, self.version = [], 10, 0, 0, "version objectpilot-guard-1"

    def request(self, command, timeout=.5):
        assert og.is_guard_command(command) or command == "EXT version?"
        self.sent.append(command)
        if command == "EXT version?":
            return self.version, 1., 1.01
        if command == og.STATUS_QUERY:
            self.sequence += 4
            return f"opg {self.sequence} 8 600 1 {self.state} 0 {self.trips} 77", 1., 1.01
        if command == og.DEBUG_QUERY:
            return "opd 20000 21 100 2 11 512 0 0", 1., 1.01
        if command.startswith("EXT DIY arm"):
            self.state = 1
        if command == og.DISARM:
            self.state = 0
        if command == og.ACKNOWLEDGE and self.state == 2:
            self.state = 1
        return "opg ok", 1., 1.01


def test_session_arms_polls_and_sends_the_display_only_on_change():
    link = FakeLink()
    session = og.GuardSession(link)
    assert session.present()
    session.arm(.35, .45)
    for phase in ("search", "search", "face", "face", "sweep", "track", "track"):
        session.show(phase)
    assert [c for c in link.sent if c.startswith("EXT DIY st")] == [
        "EXT DIY st 2 0", "EXT DIY st 3 1", "EXT DIY st 3 2", "EXT DIY st 6 0"]
    s, events = session.poll()
    assert s.state == "armed" and events == []
    link.state, link.trips = 2, 1
    s, events = session.poll()
    assert s.state == "tripped" and events == ["trip"]
    session.acknowledge()
    assert session.poll()[0].state == "armed"
    session.disarm()
    assert session.poll()[0].state == "disarmed"


def test_session_refuses_an_error_reply_and_bench_stops_on_stock_firmware():
    class Refusing(FakeLink):
        def request(self, command, timeout=.5):
            if command.startswith("EXT DIY arm"):
                return "opg error", 1., 1.01
            return super().request(command, timeout)
    with pytest.raises(RuntimeError):
        og.GuardSession(Refusing()).arm()
    stock = FakeLink()
    stock.version = "version esp32v1.0.0.22"
    lines = []
    summary = og.bench(stock, .1, echo=lines.append)
    assert summary == dict(firmware="version esp32v1.0.0.22", present=False)
    assert stock.sent == ["EXT version?"]                 # nothing else was sent to stock firmware


def test_bench_summary_counts_fresh_readings():
    link = FakeLink()
    summary = og.bench(link, .35, arm=(.35, .45), echo=lambda line: None)
    assert summary["present"] and summary["polls"] >= 3
    assert summary["fresh_polls"] == summary["polls"]-1
    assert link.sent[-2] == og.DISARM                     # disarmed before the last counters


def test_guard_replies_cannot_satisfy_an_unrelated_request():
    snap = "opt 1000 47 100 800 497 2 0"
    assert og.parse_trip(snap) == og.TripSnapshot(1000, 47, 100, 800, 497, 2, 0)
    assert og.matches_guard_reply(og.TRIP_QUERY, snap)
    assert not og.matches_guard_reply(og.STATUS_QUERY, snap)
    for wrong in ("opg ok", "ok", "opd 20000 21 100 2 11 512 0 0", "opg error"):
        assert not og.matches_guard_reply(og.STATUS_QUERY, wrong)
    assert not og.matches_guard_reply(og.DISARM, "opg 1234 12 532 1 1 0 0 87")
    assert not og.is_guard_command("EXT DIY arm 300 200 700 0")
    assert not og.is_guard_command("EXT DIY arm 300 400 700 1")
    for bad in ("opt 1000 47 100 800 497 0 0", "opt 1000 47 100 1001 497 1 0",
                "opt 1000 47 100 800 0 1 0", "opt 1000 47 100 800 497 65536 0"):
        assert og.parse_trip(bad) is None


def test_phase_telemetry_is_opt_in_and_never_arms_or_moves():
    rows = []

    class MemoryLog:
        write = staticmethod(rows.append)

    f = FlightSession(None, FlightPlan(), MemoryLog())
    f.guard_phase("search")
    assert not rows
    link = FakeLink()
    f.telemetry = og.GuardSession(link)
    for phase in ("search", "search", "look", "level", "track", "land"):
        f.guard_phase(phase)
    assert [r["phase"] for r in rows] == ["search", "look", "level", "track", "land"]
    assert all(r["status"]["state"] == "disarmed" for r in rows)
    assert all(c == og.STATUS_QUERY or c.startswith("EXT DIY st ") for c in link.sent)

    def timeout(command, seconds):
        raise TimeoutError(command)

    link.request = timeout
    f.guard_phase("idle")
    assert f.telemetry is None and rows[-1]["event"] == "guard_unavailable"


def test_guard_counters_wrap():
    monitor = og.GuardMonitor()
    monitor.update(status(100, trips=65535))
    assert monitor.update(status(105, trips=0)) == ["trip"]
    assert og.parse_trip("opt 40 95 4294967290 0 280 1 0").first_ms == 0

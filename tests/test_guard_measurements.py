"""Regression fixtures only. No hardware or historical trial logs are needed."""
from dataclasses import replace
from pathlib import Path
import shutil
import subprocess

import pytest

from firmware.tof_guard.analysis.braking_model import estimated_clearance_m
from firmware.tof_guard.analysis.summarize_guard_results import summarize
from firmware.tof_guard.hardware_test.brake_response import record
from firmware.tof_guard.hardware_test.hil_profiles import load_profile, run, upload
from firmware.tof_guard.hardware_test.range_throughput import interval
from objectpilot.onboard_guard import TripSnapshot, parse_status


def test_board_throughput_counts_samples_across_clock_and_sequence_wrap():
    start = TripSnapshot(2**32-500, 2**32-10, 0, 0, 0, 0, 0)
    end = replace(start, now_ms=1500, sequence=85)
    assert interval(start, end) == dict(elapsed_ms=2000, samples=95, hz=47.5)
    with pytest.raises(ValueError):
        interval(end, replace(end, now_ms=1700, sequence=2))


class TrialSession:
    def __init__(self):
        self.snapshots = iter([TripSnapshot(100, 5, 0, 0, 0, 0, 0),
                               TripSnapshot(160, 8, 140, 0, 0, 0, 0),
                               TripSnapshot(5160, 250, 140, 4110, 487, 2, 0)])
        self.armed = False

    def poll(self):
        return parse_status("opg 5 10 1200 1 0 0 0 80", 0), []

    def trip(self):
        return next(self.snapshots)

    def arm(self):
        self.armed = True

    def disarm(self):
        self.armed = False


def test_retrips_do_not_double_weight_estimated_clearance():
    session = TrialSession()
    row = record(session, .30, .001, 1)
    assert not session.armed and row["first_ms"] == 4110
    second = dict(row, first_mm=507, trial=2, range_trips=1)
    missing = dict(row, first_ms=0, first_mm=0, trial=3, range_trips=0)
    stats = summarize([row, second, missing])["approach_by_m_s"][.30]
    assert stats["trips"] == 3 and stats["with_trip"] == 2 and stats["retrip_trials"] == 1
    assert stats["median_first_m"] == pytest.approx(.497)
    assert stats["estimated_median_at_rest_m"] == pytest.approx(.287)
    assert estimated_clearance_m(100, .3) < 0
    with pytest.raises(ValueError):
        summarize([row, row])
    with pytest.raises(ValueError):
        estimated_clearance_m(8190, .3)


def test_bench_disarms_even_if_arm_acknowledgement_is_lost():
    class LostAck(TrialSession):
        def arm(self):
            super().arm()
            raise TimeoutError("lost ack")
    session = LostAck()
    with pytest.raises(TimeoutError):
        record(session, .2, 5, 1)
    assert not session.armed


def test_hil_input_and_replies(tmp_path):
    path = tmp_path/"profile.csv"
    path.write_text("t_ms,mm\n" + "".join(f"{t},900\n" for t in range(0, 1001, 20)))
    samples = load_profile(path)

    class Port:
        sent = []
        replies = iter([b"guard-hil-1\n", b"ready\n", b"loaded\n",
                        b"result 1000 51 49 1 0 432 250 1 1\n"])

        def write(self, data):
            self.sent.append(data)

        def readline(self):
            return next(self.replies)

    port = Port()
    upload(port, samples)
    row = run(port, samples, 400)
    assert port.sent[:2] == [b"hello\n", b"load 51\n"] and port.sent[-1] == b"run 400\n"
    assert row["first_ms"] == 432 and row["requests"] == 1
    path.write_text("t_ms,mm\n0,900\n0,900\n1000,900\n")
    with pytest.raises(ValueError):
        load_profile(path)


def test_hil_wall_fault_miss_and_preexisting_trip_are_separate():
    hit = dict(kind="hil", profile="03", source="generated", sha256="test", trial=1,
               onset_ms=450, first_ms=482, range_trips=1, other_trips=0, fits=45,
               requests=1, samples=51, elapsed_ms=1000, max_late_ms=1)
    wall = dict(hit, onset_ms=-1, range_trips=0, first_ms=0, requests=0)
    early = dict(hit, trial=2, first_ms=380)
    missed = dict(hit, trial=3, range_trips=0, requests=0, first_ms=0)
    fault = dict(hit, trial=4, other_trips=1)
    stats = summarize([hit, wall, early, missed, fault])["hil_by_profile"]["03"]
    assert stats["obstacle_with_trip"] == 1 and stats["obstacle_trials"] == 4
    assert stats["wall_with_trip"] == 0 and stats["median_wall_hz"] == 50
    assert stats["faults"] == stats["early_trips"] == 1
    assert stats["median_decision_ms"] == 32
    with pytest.raises(ValueError):
        summarize([wall, dict(hit, source="recorded")])


def test_guard_cpp_regressions_and_sketch_syntax(tmp_path):
    compiler = shutil.which("g++") or shutil.which("clang++")
    if not compiler:
        pytest.skip("requires a C++11 compiler")
    guard = Path(__file__).resolve().parents[1]/"firmware"/"tof_guard"
    host = guard/"host_test"
    binary = tmp_path/"guard_tests.exe"
    subprocess.run([compiler, "-std=c++11", str(host/"test_main.cpp"), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], cwd=tmp_path, check=True)
    for sketch in (guard/"objectpilot_guard"/"objectpilot_guard.ino",
                   guard/"hardware_test"/"guard_hil"/"guard_hil.ino"):
        subprocess.run([compiler, "-std=c++11", "-x", "c++", "-fsyntax-only",
                        "-I", str(host/"stubs"), "-I", str(guard/"objectpilot_guard"), str(sketch)], check=True)

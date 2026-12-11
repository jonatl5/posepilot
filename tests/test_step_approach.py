import io
import json

import pytest

from objectpilot.step_approach import (ApproachFlight, MemoryRecorder, approach_config, approach_plan,
                                       flight_summary, main, simulate_episode)
from objectpilot.step_flight import SimAircraft, load_log, permitted_flight
from objectpilot.stepsim import default_prints, final_metrics
from objectpilot.stepwise import Decision


def quiet(*args, **kwargs):
    pass


def sim_flight(pose, plan=None, aircraft_class=SimAircraft, seed=61000, config=None, prints=None):
    plan = plan or approach_plan(config)
    aircraft = aircraft_class(seed, plan, pose=pose, prints=prints)
    recorder = MemoryRecorder(aircraft.clock)
    return ApproachFlight(aircraft, plan, recorder, config, clock=aircraft.clock, echo=quiet), aircraft, recorder


def test_simulated_oblique_starts_arrive_square_through_the_full_flight_loop(tmp_path):
    for seed in (60002, 60024):                 # 26 and 49 degrees off the print's normal in stepsim.scenario
        row, flight, recorder = simulate_episode(seed, approach_plan(), log_dir=tmp_path/str(seed))
        assert row["outcome"] == "arrived" and row["success"] and row["squared"], row
        rows = load_log(recorder.path)
        commands = [r["command"] for r in rows if r["event"] == "command" and r["kind"] != "preflight"]
        assert commands[0] == "takeoff" and commands[1].startswith("up ") and commands[-1] == "land"
        assert all(permitted_flight(c) for c in commands)
        summary = flight_summary(rows)
        assert summary["planner_outcome"] == "arrived" and "sweep" in summary["commands_by_phase"]
        assert summary["min_tof_m"] >= .42


def test_planner_command_outside_the_allowlist_aborts_and_lands():
    flight, aircraft, recorder = sim_flight((-1.5, 0., 0.))
    flight.planner.decide = lambda obs: Decision("cw 180", "face", "test")
    assert flight.run(confirm=lambda text: True) == "planner_command_refused: cw 180"
    sent = [r["command"] for r in recorder.rows if r["event"] == "command"]
    assert "cw 180" not in sent and sent[-1] == "land" and not aircraft.airborne


def test_flight_layer_aborts_inside_its_own_minimum_range():
    flight, aircraft, recorder = sim_flight((-.30, 0., 0.))            # inside the 0.32 m abort range
    assert flight.run(confirm=lambda text: True) == "too_close"
    sent = [r["command"] for r in recorder.rows if r["event"] == "command"]
    assert sent[-2:] == ["back 20", "land"]


def test_long_planner_waits_send_a_keepalive():
    flight, aircraft, recorder = sim_flight((-1.5, 0., 0.))
    waits = iter([Decision(None, "final", "arrival_hold")]*20+[Decision(None, "final", "arrived", "arrived")])
    flight.planner.decide = lambda obs: next(waits)
    assert flight.run(confirm=lambda text: True) == "arrived"
    airborne = [r for r in recorder.rows if r["event"] == "command" and r["t"] > 0 and r["command"] == "battery?"]
    assert airborne, "no keepalive during 20 planner waits"


def test_ctrl_c_during_the_planner_loop_lands():
    class Interrupted(SimAircraft):
        moves = 0

        def send(self, command, timeout):
            if command.split()[0] in ("forward", "back", "left", "right", "cw", "ccw"):
                Interrupted.moves += 1
                if Interrupted.moves == 5:
                    raise KeyboardInterrupt
            return super().send(command, timeout)

    flight, aircraft, recorder = sim_flight((-2.2, .3, .2), aircraft_class=Interrupted)
    assert flight.run(confirm=lambda text: True) == "operator_interrupt"
    assert [r["command"] for r in recorder.rows if r["event"] == "command"][-1] == "land"
    assert not aircraft.airborne


def test_cli_simulates_writes_summaries_and_refuses_unsafe_use(tmp_path, monkeypatch):
    out = tmp_path/"sim"
    assert main(["simulate", "--episodes", "3", "--seed", "60000", "--keep-logs", "1",
                 "--noise", "configs/tt_step_noise_measured.json", "--out", str(out)]) == 0
    summary = json.loads((out/"summary.json").read_text(encoding="utf-8"))
    measured = json.loads(open("configs/tt_step_noise_measured.json", encoding="utf-8").read())
    assert summary["results"]["episodes"] == 3 and summary["noise"]["move_scale_sd"] == measured["move_scale_sd"]
    assert (out/"episodes.csv").exists() and (out/"episode-60000"/"summary.json").exists()
    assert main(["summary", str(out/"episode-60000"/"flight.jsonl")]) == 0
    with pytest.raises(SystemExit):
        main(["simulate", "--episodes", "3", "--out", str(out)])               # existing folder
    with pytest.raises(SystemExit):
        main(["simulate", "--episodes", "3", "--seed", "59999", "--out", str(tmp_path/"reserved")])
    monkeypatch.setattr("sys.stdin", io.StringIO(""))
    with pytest.raises(SystemExit):
        main(["fly", "--out", str(tmp_path/"fly")])
    assert not (tmp_path/"fly").exists()


def test_refused_takeoff_sends_no_landing():
    class Hot(SimAircraft):
        def send(self, command, timeout):
            return "error, high temp" if command == "takeoff" else super().send(command, timeout)

    flight, aircraft, recorder = sim_flight((-1.5, 0., 0.), aircraft_class=Hot)
    assert flight.run(confirm=lambda text: True) == "takeoff_refused: error, high temp"
    assert "land" not in [r["command"] for r in recorder.rows if r["event"] == "command"]


def test_free_height_flight_finds_prints_at_any_height_and_arrives_level(tmp_path):
    config = approach_config(free_height=True)
    for seed in (60001, 60008, 60012):
        row, flight, recorder = simulate_episode(seed, approach_plan(config), config, log_dir=tmp_path/str(seed))
        assert row["outcome"] == "arrived" and abs(row["height_error_m"]) <= .08, row
        rows = load_log(recorder.path)
        commands = [r["command"] for r in rows if r["event"] == "command" and r["kind"] != "preflight"]
        assert all(permitted_flight(c) for c in commands) and commands[-1] == "land"
        vertical = flight_summary(rows)["vertical"]
        assert vertical["free_height"] and abs(vertical["implied_minus_taped_cm"]) <= 5      # true print height
        assert vertical["height_range_cm"][0] >= 50 and vertical["height_range_cm"][1] <= 200


def test_low_print_out_of_the_first_level_view_is_found_on_the_second_level():
    config = approach_config(free_height=True)
    # Cup print 65 cm up, start 1.5 m away and turned away: below the view from 170 cm.
    flight, aircraft, recorder = sim_flight((-1.5, .2, 2.6), config=config, prints=default_prints((1.45, .65, 1.45)))
    assert flight.run(confirm=lambda text: True) == "arrived"
    assert flight.planner.level_index == 1
    reasons = [r["reason"] for r in recorder.rows if r["event"] == "command" and "reason" in r]
    assert "search_level" in reasons and "level" in reasons
    metrics = final_metrics(aircraft.world, aircraft.target, "arrived", config.stand_off_m, config.minimum_m, True,
                            aircraft.hover_z)
    assert abs(metrics["height_error_m"]) <= .08 and abs(metrics["lateral_m"]) <= .10
    heights = [r["height_cm"] for r in recorder.rows if r["event"] == "observe" and r["tag"] != "ground"]
    assert min(heights) >= 50


def test_flight_layer_refuses_a_vertical_step_past_its_height_limits():
    config = approach_config(free_height=True)
    for command in ("up 100", "down 100"):
        flight, aircraft, recorder = sim_flight((-1.5, 0., 0.), config=config)
        steps = iter([Decision("down 60", "search", "test")]*(command == "down 100")+[Decision(command, "face", "test")])
        flight.planner.decide = lambda obs: next(steps)
        assert flight.run(confirm=lambda text: True).startswith(f"vertical_blocked: {command}")
        sent = [r["command"] for r in recorder.rows if r["event"] == "command"]
        assert command not in sent and sent[-1] == "land" and not aircraft.airborne


def test_cli_free_height_simulates_and_checks_its_height_arguments(tmp_path):
    out = tmp_path/"free"
    assert main(["simulate", "--free-height", "--episodes", "3", "--seed", "60000", "--keep-logs", "1",
                 "--out", str(out)]) == 0
    summary = json.loads((out/"summary.json").read_text(encoding="utf-8"))
    assert summary["plan"]["height_cm"] == 170 and summary["plan"]["max_seconds"] == 300
    assert summary["plan"]["min_height_cm"] == 40 and summary["plan"]["max_height_cm"] == 220
    assert summary["results"]["arrived_median_abs_height_error_m"] <= .08
    episode = json.loads((out/"episode-60000"/"summary.json").read_text(encoding="utf-8"))
    assert episode["vertical"]["taped_target_height_cm"] is not None
    for bad in (["--search-heights", "170", "40"], ["--max-height-cm", "230"], ["--min-height-cm", "170"],
                ["--search-heights", "200"]):
        with pytest.raises(SystemExit):
            main(["simulate", "--free-height", "--episodes", "1", "--out", str(tmp_path/"bad"), *bad])
    assert not (tmp_path/"bad").exists()


def test_cli_free_height_search_looks_both_ways_uses_glimpses_and_takes_a_battery_limit(tmp_path):
    out = tmp_path/"free"
    assert main(["simulate", "--free-height", "--episodes", "2", "--keep-logs", "1", "--out", str(out),
                 "--min-battery-takeoff", "45"]) == 0
    assert json.loads((out/"summary.json").read_text(encoding="utf-8"))["plan"]["min_battery_takeoff"] == 45
    rows = load_log(out/"episode-60000"/"flight.jsonl")
    planner = rows[0]["planner"]
    assert planner["search_both_sides"] and planner["glimpse"] and planner["search_deg"] == 30
    assert all("glimpse" in row for row in rows if row["event"] == "observe")
    with pytest.raises(SystemExit):                          # the flight lands at 25%
        main(["simulate", "--free-height", "--episodes", "1", "--out", str(tmp_path/"bad"), "--min-battery-takeoff", "30"])
    assert main(["simulate", "--episodes", "1", "--keep-logs", "1", "--out", str(tmp_path/"fixed")]) == 0
    fixed = load_log(tmp_path/"fixed"/"episode-60000"/"flight.jsonl")[0]
    assert not fixed["planner"]["search_both_sides"] and not fixed["planner"]["glimpse"]      # as flown
    assert fixed["plan"]["min_battery_takeoff"] == 40


def test_fast_flight_takes_one_long_fast_step_from_far_away_and_arrives(tmp_path):
    from dataclasses import replace

    from objectpilot.step_approach import FAST, FAST_PLAN
    config = approach_config(**FAST)
    flight, aircraft, recorder = sim_flight((-2.6, .1, 0.), plan=replace(approach_plan(config), **FAST_PLAN), config=config)
    assert flight.run(confirm=lambda text: True) == "arrived"
    commands = [r["command"] for r in recorder.rows if r["event"] == "command" and r["kind"] != "preflight"]
    assert all(permitted_flight(c) for c in commands)
    k = commands.index("speed 50")
    assert commands[k+1] == "forward 100"
    after = [c for c in commands[k+2:] if c.split()[0] in ("forward", "back", "left", "right", "up", "down")]
    assert commands[commands.index(after[0])-1] == "speed 30" or int(after[0].split()[1]) >= 60    # precise steps: slow
    assert sum(c.startswith("speed") for c in commands) <= 4
    summary = flight_summary(recorder.rows)
    assert summary["commands_by_reason"]["approach_far"] >= 1 and summary["time"]["commands"] == summary["planner_commands"]
    slow, _, slow_rows = sim_flight((-2.6, .1, 0.))
    assert slow.run(confirm=lambda text: True) == "arrived"
    assert flight.planner.commands < slow.planner.commands
    out = tmp_path/"fast"
    assert main(["simulate", "--free-height", "--fast", "--episodes", "2", "--keep-logs", "1", "--out", str(out)]) == 0
    start = load_log(out/"episode-60000"/"flight.jsonl")[0]
    assert start["planner"]["far_step_max_m"] == 1. and start["plan"]["quick_frames"] == 3
    assert start["plan"]["fast_speed_cm_s"] == 50 and start["planner"]["lateral_tol_m"] == .04

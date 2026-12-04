from dataclasses import replace
import io
import json
from pathlib import Path

import pytest

from objectpilot import objectsim
from objectpilot.object_approach import (ObjectFlight, ObjectSimAircraft, main, object_plan, object_summary,
                                         simulate_episode, surface_cm)
from objectpilot.objectwise import ObjectConfig
from objectpilot.step_approach import MemoryRecorder
from objectpilot.step_flight import load_log, permitted_flight
from objectpilot.stepsim import Noise
from objectpilot.stepwise import Decision

MEASURED = Path(__file__).parent.parent/"configs"/"tt_step_noise_measured.json"


def quiet(*args, **kwargs):
    pass


def measured_noise():
    return replace(Noise(), **json.loads(MEASURED.read_text(encoding="utf-8")))


def scene_flight(scene, noise=None):
    config = ObjectConfig(label=scene["label"])
    plan = object_plan(config)
    aircraft = ObjectSimAircraft(7, plan, scene, noise)
    recorder = MemoryRecorder(aircraft.clock)
    return ObjectFlight(aircraft, plan, recorder, config, clock=aircraft.clock, echo=quiet), aircraft, recorder


def test_object_world_boxes_grow_with_nearness_and_the_tof_misses_a_small_object():
    scene = objectsim.scenario(60000)
    target = scene["target"]
    boxes, readings = [], []
    for distance in (2.0, 1.0, .6):
        world = objectsim.ObjectWorld(None, (-distance, 0., target.z+target.height/2+.1, 0.), [target])
        boxes.append(world.thing_box(target)["h"])
        readings.append(world.tof_range())
    assert boxes[0] < boxes[1] < boxes[2]
    assert boxes[0]*(2.0-target.width/2) == pytest.approx(boxes[2]*(.6-target.width/2), rel=.12)
    assert readings[0] is None and readings[2] == pytest.approx(.6-target.width/2)


def test_simulated_objects_are_reached_through_the_full_flight_loop(tmp_path):
    seen = set()
    for seed in (60000, 60002, 60007, 60012):
        row, flight, recorder = simulate_episode(seed, noise=measured_noise(), log_dir=tmp_path/str(seed))
        seen.add(row["label"])
        assert row["outcome"] == "arrived" and row["success"], row
        assert row["min_object_m"] >= .40 and not row["over_support"]
        rows = load_log(recorder.path)
        commands = [r["command"] for r in rows if r["event"] == "command" and r["kind"] != "preflight"]
        assert commands[0] == "takeoff" and commands[-1] == "land" and all(permitted_flight(c) for c in commands)
        assert not any(c.startswith(("left ", "right ")) for c in commands)
        summary = object_summary(rows)
        assert summary["planner_outcome"] == "arrived"
        sources = {sample[0] for sample in summary["object"]["size"]["samples"]}
        assert "prior" in sources and sources & {"parallax", "forward"}
        assert summary["object"]["final"]["range_m"] == pytest.approx(row["goal_m"], abs=.15)
    assert len(seen) >= 2


def test_flight_loop_success_rate_with_flight_noise():
    rows = [simulate_episode(seed, noise=measured_noise())[0] for seed in range(61000, 61040)]
    summary = objectsim.summarize_results(rows)
    assert summary["success"] >= .9, summary
    assert summary["closer_than_35_cm"] == 0 and summary["over_a_support"] == 0
    assert all(r["outcome"] in ("arrived", "not_found") for r in rows), summary["outcomes"]


def test_forward_tof_never_on_the_object_still_arrives():
    rows = [simulate_episode(seed, noise=measured_noise(), tof_cover=9.)[0] for seed in range(61000, 61030)]
    summary = objectsim.summarize_results(rows)
    assert summary["success"] >= .85 and summary["closer_than_35_cm"] == 0, summary


def test_table_under_the_aircraft_flies_the_step_back_and_lands():
    # The object stands a metre behind the table edge: the stop would lie over the table.
    scene = objectsim.scenario(60002)
    assert scene["supports"], "seed 60002 stands on a support"
    old = scene["supports"][0]
    scene["supports"] = [objectsim.Support(-1.05, old.x1, -2., 2., old.top)]
    scene["pose"] = (-2.2, 0., 0., 0.)
    flight, aircraft, recorder = scene_flight(scene)
    outcome = flight.run(confirm=lambda text: True)
    assert outcome.startswith("surface_below"), outcome
    sent = [r["command"] for r in recorder.rows if r["event"] == "command"]
    assert sent[-1] == "land" and sent[-2].startswith("back ") and sent[-3] == sent[-2].replace("back", "forward")
    assert aircraft.world.x < -1.05 and not aircraft.airborne      # back in front of the table before landing


def test_surface_height_rises_over_a_table_whichever_height_the_aircraft_holds():
    floor = surface_cm(dict(h=130., tof=101.))
    assert surface_cm(dict(h=130., tof=26.))-floor == 75        # kept its height above the floor
    assert surface_cm(dict(h=200., tof=99.))-floor == 72        # climbed to keep its height above the table
    assert abs(surface_cm(dict(h=130., tof=97.))-floor) < 10    # open floor, flights: within 5 cm
    assert surface_cm(dict(h=130.)) is None and surface_cm(dict(h=130., tof=6553.)) is None


def test_planner_command_outside_the_allowlist_aborts_and_lands():
    flight, aircraft, recorder = scene_flight(objectsim.scenario(60000))
    flight.planner.decide = lambda obs: Decision("forward 180", "face", "test")
    assert flight.run(confirm=lambda text: True) == "planner_command_refused: forward 180"
    sent = [r["command"] for r in recorder.rows if r["event"] == "command"]
    assert "forward 180" not in sent and sent[-1] == "land" and not aircraft.airborne


def test_checklist_names_the_object_and_the_edge_of_the_table():
    flight, _, _ = scene_flight(objectsim.scenario(60000))
    text = flight.checklist()
    assert flight.p.label in text and "FRONT EDGE" in text and 'Type "fly"' in text


def test_decision_rows_carry_both_ranges_and_the_size():
    row, flight, recorder = simulate_episode(60000)
    ranged = [r for r in recorder.rows if r["event"] == "decision" and r["box_range_m"] is not None]
    assert ranged and all(r["range_m"] <= r["box_range_m"]*1.13 for r in ranged)
    assert all({"goal_m", "tof_m", "tof_used", "size_k", "size_sd"} <= set(r) for r in ranged)
    assert [r for r in recorder.rows if r["event"] == "size"][-1]["k"] == pytest.approx(flight.planner.size.k, abs=1e-3)


def test_command_line_simulates_and_refuses_reserved_seeds_and_existing_folders(tmp_path, capsys):
    out = tmp_path/"sim"
    assert main(["simulate", "--out", str(out), "--episodes", "3", "--seed", "60000", "--keep-logs", "1"]) == 0
    summary = json.loads((out/"summary.json").read_text(encoding="utf-8"))
    assert summary["results"]["episodes"] == 3 and (out/"episode-60000"/"flight.jsonl").exists()
    assert main(["summary", str(out/"episode-60000"/"flight.jsonl")]) == 0
    assert "size: k" in capsys.readouterr().out
    for arguments in (["simulate", "--out", str(out)],
                      ["simulate", "--out", str(tmp_path/"reserved"), "--seed", "20000"],
                      ["simulate", "--out", str(tmp_path/"near"), "--stand-off-m", "0.45"]):
        with pytest.raises(SystemExit):
            main(arguments)


def test_fly_and_look_need_a_terminal_and_never_reach_the_network_without_one(tmp_path, monkeypatch):
    import objectpilot.object_approach as module
    monkeypatch.setattr(module, "TelloAircraft", lambda *a, **k: pytest.fail("aircraft opened without a terminal"))
    monkeypatch.setattr(module.sys, "stdin", io.StringIO())
    monkeypatch.setattr(module.Path, "exists", lambda self: self.suffix == ".pt")
    for mode in ("fly", "look"):
        with pytest.raises(SystemExit):
            main([mode, "--class-name", "bottle", "--out", str(tmp_path/mode)])

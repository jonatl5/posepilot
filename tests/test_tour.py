import io
import json
import math
import types

import numpy as np
import pytest

from objectpilot.step_approach import FREE_SEARCH, TOUR_MAX_SECONDS, approach_config, approach_plan, main, simulate_episode
from objectpilot.step_flight import Abort, TelloAircraft
from objectpilot.stepsim import Camera, Print
from objectpilot.stepwise import Decision, StepObservation
from objectpilot.tour import Sighting, TourPlanner, crossing
from objectpilot.vision import Detection


def free_config():
    return approach_config(free_height=True, **FREE_SEARCH)


def tour(seed, noise=None):
    config = free_config()
    return simulate_episode(seed, approach_plan(config, max_seconds=TOUR_MAX_SECONDS), config, noise, targets=2)


def seen(cx=.5, cy=.5, h=.12, yaw=0., height=170., tof=None, conf=.9):
    return StepObservation((cx, cy, .1, h), 1., tof, yaw, conf, height)


def unseen(yaw=0., height=170., tof=None):
    return StepObservation(None, 0., tof, yaw, None, height)


def test_two_sightings_from_one_spot_place_the_second_print_beside_the_first():
    camera = Camera()
    pose = (-2.4, .3, 1.7, math.radians(5))                   # 5 degrees clockwise of the wall normal
    prints = [Print("bag", -.2, 1.3, .2, .2), Print("cup", 1.1, .8, .2, .2)]
    sightings = []
    for target in prints:
        box = camera.box(pose, target)
        ex_deg = math.degrees(math.atan(2*(box["cx"]-.5)*math.tan(math.radians(camera.hfov_deg)/2)))
        sightings.append(Sighting(target.label, 5+ex_deg, ex_deg, box["cy"], box["h"], 170., .9, 1.))
    first_range = math.hypot(2.4, .5)                          # horizontal distance to the bag print
    lateral, height, perp = crossing(*sightings, 0., first_range, camera.tilt_deg,
                                     math.tan(math.radians(camera.vfov_deg)/2))
    assert abs(lateral-1.3) < .05 and abs(perp-2.4) < .03 and abs(height-80) < 4
    steep = Sighting("cup", 75., 0., .5, .1, 170., .9, 1.)
    assert crossing(sightings[0], steep, 0., first_range, 11.5, .38) is None      # the tangent is useless there


def test_survey_keeps_turning_for_the_second_target_then_returns_to_the_first():
    planner = TourPlanner(free_config(), ["cup", "bag"])
    yaw, commands = 0., []
    for view in range(6):
        cup = seen(cx=.55, yaw=yaw) if view == 0 else unseen(yaw)
        decision = planner.decide({"cup": cup, "bag": unseen(yaw)})
        commands.append((decision.phase, decision.reason, decision.command))
        if decision.command:
            verb, value = decision.command.split()
            yaw += int(value) if verb == "cw" else -int(value)
            planner.applied(decision.command, "ok")
    assert [c for _, _, c in commands[:4]] == ["ccw 30", "cw 60", "cw 30", "cw 30"]      # the planner's search pattern
    assert all(phase == "survey" for phase, _, _ in commands[:4])
    assert commands[4][1] == "survey_done" and planner.stage == "approach" and planner.label == "cup"
    assert commands[5] == ("tour", "to_sighting", "ccw 87")                             # back until the cup is centered
    events = planner.take_events()
    assert [e["kind"] for e in events] == ["sighting", "survey_done", "target"]
    assert events[1]["why"] == "enough_views" and events[1]["missing"] == ["bag"]
    assert abs(planner.sightings["cup"].bearing-math.degrees(math.atan(.1*math.tan(math.radians(27))))) < .01


def test_crossing_backs_off_levels_strafes_and_measures_the_rest_from_the_box():
    planner = TourPlanner(free_config(), ["cup", "bag"])
    planner.take_events()
    planner._fresh("bag")
    planner.stage = "transit"
    planner.transit = dict(lateral_m=1.5, height_cm=66., perp_m=2.3, range_m=1., normal=0., backed=False, turns=0,
                           climbs=0, strafes=0, clearances=0)

    def step(bag):
        decision = planner.decide({"cup": unseen(), "bag": bag})
        if decision.command:
            planner.applied(decision.command, "ok")
        return decision.phase, decision.reason, decision.command
    assert step(unseen(height=100., tof=.50)) == ("transit", "transit_back", "back 50")
    assert step(unseen(yaw=6., height=100., tof=1.)) == ("transit", "transit_heading", "ccw 6")
    assert step(unseen(height=150., tof=1.)) == ("transit", "transit_level", "down 60")   # 66 cm print: lens at 86 cm
    assert step(unseen(height=90., tof=1.)) == ("transit", "transit_strafe", "right 80")
    assert step(unseen(height=90., tof=.70)) == ("transit", "transit_clearance", "back 20")
    assert step(seen(cx=.75, height=90., tof=1.)) == ("transit", "transit_strafe", "right 25")   # measured: 0.25 m
    phase, reason, command = step(seen(cx=.52, height=90., tof=1.))
    assert planner.stage == "approach" and phase in ("search", "face", "sweep")           # the print's own planner
    assert step(unseen(height=90., tof=.38))[1] == "too_close"


def test_simulated_tour_crosses_to_the_second_print_without_searching_again():
    row, flight, recorder = tour(60000)
    assert row["outcome"] == "arrived" and row["success"] and row["targets_arrived"] == 2, row
    assert row["survey"] == "all_seen" and row["t2_via"] == "crossing"
    assert abs(row["t2_plan_lateral_error_m"]) < .2 and abs(row["t2_plan_height_error_m"]) < .1
    rows = recorder.rows
    done = [k for k, r in enumerate(rows) if r["event"] == "tour" and r["kind"] == "target_done"]
    between = [r for r in rows[done[0]:done[1]] if r["event"] == "command"]
    assert not any(r.get("reason") in ("search", "look", "look_back") for r in between)
    assert [r["command"].split()[0] for r in between if r["kind"] == "transit"][0] == "back"
    assert sum(r.get("reason") == "transit_strafe" for r in between) >= 2                # bottle to bag: 2 m along the wall
    assert max(int(r["command"].split()[1]) for r in between if r["command"].startswith(("cw", "ccw"))) <= 60
    assert flight.detecting == ("bag", ()) and flight.p.label == "bag"                   # one label once the survey is over
    assert row["min_clearance_m"] >= .35


def test_second_print_missed_by_the_survey_is_looked_for_from_farther_back_and_approached_square():
    row, flight, recorder = tour(60023)
    assert row["outcome"] == "arrived" and row["success"] and row["survey"] == "enough_views" and row["t2_via"] == "look", row
    rows = recorder.rows
    done = [k for k, r in enumerate(rows) if r["event"] == "tour" and r["kind"] == "target_done"]
    between = [r for r in rows[done[0]:done[1]] if r["event"] == "command"]
    backs = [int(r["command"].split()[1]) for r in between[:2]]
    assert all(r["reason"] == "look_back" for r in between[:2]) and 140 <= sum(backs) <= 160    # to 2 m from the wall
    assert between[2]["reason"] == "look"
    seen_at = next(r for r in rows if r["event"] == "tour" and r["kind"] == "look_seen")
    assert abs(seen_at["off_normal_deg"]) >= 20
    assert any(r.get("reason") == "transit_strafe" for r in between)                     # in front of it before the approach
    assert row["min_clearance_m"] >= .35


def test_tour_reports_partial_when_a_target_is_not_on_the_wall():
    config = free_config()
    plan = approach_plan(config, max_seconds=TOUR_MAX_SECONDS)
    from objectpilot.step_approach import ApproachFlight, MemoryRecorder, flight_summary
    from objectpilot.step_flight import SimAircraft
    prints = [Print("cup", 0., 1.2, .194, .188), Print("bag", 9., 1.2, .17, .19)]          # the bag is out of reach
    aircraft = SimAircraft(61000, plan, pose=(-2., .2, 0.), prints=prints)
    recorder = MemoryRecorder(aircraft.clock)
    flight = ApproachFlight(aircraft, plan, recorder, config, clock=aircraft.clock, echo=lambda *a, **k: None,
                            targets=["cup", "bag"])
    assert "the cup print, then the bag print" in flight.checklist() and "Tour:" in flight.checklist()
    assert flight.run(confirm=lambda text: True) == "partial"
    summary = flight_summary(recorder.rows)["tour"]
    assert [(t["label"], t["outcome"], t["via"]) for t in summary["targets"]] == [("cup", "arrived", "sighting"),
                                                                                 ("bag", "not_found", "look")]
    turns = [r["command"] for r in recorder.rows if r["event"] == "command" and r.get("reason") == "look"]
    assert turns[:4] == ["ccw 30", "ccw 30", "cw 90", "cw 30"]                           # never a full turn at the wall
    assert abs(aircraft.world.y) < .15 and aircraft.world.min_clearance >= .35


def test_cli_simulates_tours_and_checks_the_target_arguments(tmp_path, monkeypatch):
    out = tmp_path/"tours"
    assert main(["simulate", "--free-height", "--targets", "2", "--episodes", "3", "--keep-logs", "1",
                 "--out", str(out)]) == 0
    saved = json.loads((out/"summary.json").read_text(encoding="utf-8"))
    assert saved["plan"]["max_seconds"] == TOUR_MAX_SECONDS and saved["plan"]["min_battery_takeoff"] == 60
    assert saved["results"]["episodes"] == 3 and "crossing" in saved["results"]
    flight = json.loads((out/"episode-60000"/"summary.json").read_text(encoding="utf-8"))
    assert len(flight["tour"]["targets"]) == 2 and flight["tour"]["survey"]["why"]
    assert main(["summary", str(out/"episode-60000"/"flight.jsonl")]) == 0
    monkeypatch.setattr("sys.stdin", io.StringIO(""))
    for bad in (["--targets", "2"], ["--class-name", "cup", "cup"], ["--listen", "--class-name", "cup", "bottle"],
                ["--class-name", "cup", "bottle", "--targets", "3"], ["--class-name", "cup", "bottle", "--transit-m", "1.4"],
                ["--class-name", "cup", "bottle"]):                                      # the last: no terminal
        with pytest.raises(SystemExit):
            main(["fly", "--out", str(tmp_path/"fly"), *bad])
        assert not (tmp_path/"fly").exists()


def test_detector_reports_every_tour_label_and_the_first_model_takes_over_only_if_it_sees_the_target():
    class FakeDetector:
        def __init__(self, height):
            self.label, self.also, self.height, self.calls = "handbag", (), height, 0
            self.model = types.SimpleNamespace(names={0: "cup", 1: "handbag"})

        def detect(self, frame, timestamp, frame_id, imgsz=None):
            self.calls += 1
            return [Detection(.5, .5, .1, self.height, .8, timestamp, frame_id, self.label)] if self.height else []

    class FakeVideo:
        error, n = None, 0

        def latest(self):
            self.n += 1
            return types.SimpleNamespace(frame_id=self.n, image=np.zeros((720, 960, 3), np.uint8), captured_at=0.)

    def no_reply(command, timeout):
        raise TimeoutError

    aircraft = TelloAircraft.__new__(TelloAircraft)             # no weights, no sockets
    aircraft.detector, aircraft.far = FakeDetector(0.), FakeDetector(.30)
    aircraft.tile_below_h, aircraft.wide, aircraft.last_frame_id, aircraft.focus = .2, True, None, False
    aircraft.video, aircraft.link = FakeVideo(), types.SimpleNamespace(request=no_reply)
    aircraft.listener = types.SimpleNamespace(latest={})
    # December 3: YOLO11m finds the backpack print, YOLO11s does not. A large box from the far model
    # alone must not hand the frames to a first model that is blind to this print.
    for _ in range(2):
        assert aircraft.observe(2)["detection"] == "full+far" and aircraft.wide
    aircraft.detector.height = .30
    assert aircraft.observe(2)["detection"] == "full+far" and not aircraft.wide
    aircraft.set_label("cup", ("handbag",))
    assert aircraft.wide and (aircraft.far.label, aircraft.far.also, aircraft.detector.also) == ("cup", ("handbag",), ("handbag",))
    aircraft.set_label("handbag")
    assert aircraft.detector.also == ()
    with pytest.raises(Abort):
        aircraft.set_label("cup", ("bag",))


def close_in(tofs, replies=None):
    """A tour that closes in on its first print, from the hover where that print's planner arrived."""
    planner = TourPlanner(free_config(), ["cup", "bag"], close_m=.15)
    planner.take_events()
    planner.stage = "approach"
    planner.inner.decide = lambda obs: Decision(None, "final", "arrived", "arrived")
    steps = []
    for k, tof in enumerate(tofs):
        decision = planner.decide({"cup": unseen(tof=tof), "bag": unseen(tof=tof)})
        if decision.command:
            planner.applied(decision.command, (replies or {}).get(k, "ok"))
        steps.append((decision.reason, decision.command))
    return planner, steps


def test_close_in_steps_to_the_wall_by_tof_and_sizes_the_last_step_from_two_looks():
    planner = TourPlanner(free_config(), ["cup", "bag"], close_m=.15)
    assert planner.inner.c.stand_off_m == .65 and planner._planner("bag").c.stand_off_m == .50    # only the first print
    planner, steps = close_in([.61, .37, .36, .16])
    assert steps == [("close_in", "forward 24"), ("close_check", None), ("close_in", "forward 21"), ("at_target", None)]
    assert abs(planner.near_floor_m-.08) < 1e-9                         # the flight layer's forward limit meanwhile
    event = planner.take_events()[0]
    assert (event["kind"], event["goal_m"], event["steps"], event["stand_off_m"], event["tof_m"]) == ("close", .15, 2, .65, .16)
    # Then on to the second print: no survey sighting here, so straight back to 2 m before any turn.
    decision = planner.decide({"cup": unseen(tof=.14), "bag": unseen(tof=.14)})
    assert (decision.reason, decision.command) == ("look_back", "back 100")
    planner.applied("back 100", "ok")
    assert planner.results == [("cup", "arrived")] and planner.near_floor_m is not None
    decision = planner.decide({"cup": unseen(tof=1.15), "bag": unseen(tof=1.15)})
    assert (decision.reason, decision.command) == ("look_back", "back 84") and planner.near_floor_m is None
    # A hover reading under the limit does not drop the planned retreat for a 20 cm one.
    planner, _ = close_in([.61, .37, .36, .16])
    decision = planner.decide({"cup": unseen(tof=.09), "bag": unseen(tof=.09)})
    assert (decision.reason, decision.command) == ("look_back", "back 100")


def test_close_in_backs_off_once_when_no_step_fits_and_never_repeats_a_failed_step_blind():
    planner, steps = close_in([.61, .27, .47, .46, .17])                 # 12 cm to go: under the SDK's 20 cm
    assert steps == [("close_in", "forward 24"), ("close_redo", "back 20"), ("close_check", None),
                     ("close_in", "forward 31"), ("at_target", None)]
    planner, steps = close_in([.61, .27, .47, .46, .27])                 # short again: it stays there
    assert steps[4] == ("at_target", None) and planner.take_events()[0]["tof_m"] == .27
    planner, steps = close_in([.61, .61], {0: "error"})                  # the aircraft refused the first step
    assert steps[:2] == [("close_in", "forward 24")]*2 and not planner.queue
    planner, steps = close_in([.61, None, None, None])                   # no range: no step
    assert steps == [("close_in", "forward 24"), ("close_no_range", None), ("close_no_range", None), ("at_target", None)]
    planner, steps = close_in([.61, .09])                                # a long step: back out
    assert steps[1] == ("too_close", "back 20")


def test_simulated_tour_closes_in_on_the_first_print_and_restores_the_forward_limit(tmp_path, monkeypatch):
    config = free_config()
    row, flight, recorder = simulate_episode(60000, approach_plan(config, max_seconds=TOUR_MAX_SECONDS), config,
                                             targets=2, close_m=.15)
    assert row["outcome"] == "arrived" and row["success"] and row["targets_arrived"] == 2, row
    assert .10 <= row["t1_close_m"] <= .22 and abs(row["t2_perpendicular_m"]-.50) < .08 and row["min_clearance_m"] >= .08
    rows = recorder.rows
    assert [r["text"] for r in rows if r["event"] == "note"][:2] == ["forward range limit 0.08 m",
                                                                    "forward range limit 0.32 m"]
    assert flight.p.min_tof_m == flight.usual_min_tof_m
    assert "CLOSE-IN" in flight.checklist() and "15 cm" in flight.checklist()
    done = [k for k, r in enumerate(rows) if r["event"] == "tour" and r["kind"] == "target_done"]
    closing = [r["command"] for r in rows[:done[0]] if r["event"] == "command" and r["kind"] == "close"]
    assert [c for c in closing if not c.startswith("forward")] in ([], ["back 20"])      # at most one step redone
    assert 2 <= sum(c.startswith("forward") for c in closing) <= 3
    after = next(r for r in rows[done[0]:] if r["event"] == "command")
    assert after["reason"] == "transit_back" and 75 <= int(after["command"].split()[1]) <= 95    # to 1 m from the wall
    out = tmp_path/"close"
    assert main(["simulate", "--free-height", "--targets", "2", "--close-m", "0.15", "--episodes", "2", "--keep-logs", "0",
                 "--out", str(out)]) == 0
    assert json.loads((out/"summary.json").read_text(encoding="utf-8"))["results"]["close"]["flights"] == 2
    monkeypatch.setattr("sys.stdin", io.StringIO(""))
    for bad in (["--class-name", "cup", "--close-m", "0.15"], ["--class-name", "cup", "bottle", "--close-m", "0.10"],
                ["--class-name", "cup", "bottle", "--close-m", "0.35"]):
        with pytest.raises(SystemExit):
            main(["fly", "--out", str(tmp_path/"fly"), *bad])
        assert not (tmp_path/"fly").exists()

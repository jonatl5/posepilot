import math

import pytest

from objectpilot.objectwise import ObjectConfig, ObjectPlanner, SizeEstimate, fit_height, stop_range, whole
from objectpilot.stepwise import StepObservation, check_command

TAN_V = math.tan(math.radians(ObjectConfig.vfov_deg)/2)
TAN_H = math.tan(math.radians(ObjectConfig.hfov_deg)/2)
TILT = math.radians(ObjectConfig.tilt_deg)


def view(range_m, lens_m, middle_m, height_m, width_m=.07, cx=.5, tof=None, yaw=0., seen=1.):
    """Observation of an upright object range_m ahead: its middle middle_m above the floor, the lens lens_m."""
    cy = .5+math.tan(math.atan2(lens_m-middle_m, range_m)-TILT)/(2*TAN_V)
    box = (cx, cy, width_m/range_m/(2*TAN_H), height_m/range_m/(2*TAN_V))
    return StepObservation(box, seen, tof, yaw, .9, 100*lens_m)


def found(planner, obs):
    """Skip the search: the planner has the target and stands on its search level."""
    planner.phase, planner.level_goal = "face", None
    return planner.decide(obs)


def test_size_estimate_starts_at_the_class_height_and_follows_measurements():
    size = SizeEstimate(.29, .35)
    assert size.k == pytest.approx(.29) and size.sd == pytest.approx(.35)
    size.add(.36, .08, "parallax")
    assert .345 < size.k < .36 and size.sd < .12
    size.add(.20, .08, "forward")                 # disagrees by far more than 8%: the result says so
    assert size.sd > .25


def test_whole_box_touches_no_edge():
    assert whole((.5, .5, .1, .3)) and not whole((.5, .86, .1, .3)) and not whole((.04, .5, .1, .3))


def test_first_sight_levels_on_the_object_and_the_vertical_move_measures_its_size():
    # A bottle 27 cm tall (the class says 22) on a table, 1.8 m away, seen from the 130 cm level.
    planner = ObjectPlanner(ObjectConfig(label="bottle"))
    decision = found(planner, view(1.8, 1.30, .85, .27))
    verb, value = check_command(decision.command)
    assert decision.reason == "level" and verb == "down"
    planner.applied(decision.command, "ok")
    planner.decide(view(1.8, 1.30-value/100, .85, .27))
    source, k, sd = planner.size.report()["samples"][-1]
    assert source == "parallax" and k == pytest.approx(.27/(2*TAN_V), rel=.04)
    assert planner.size.k == pytest.approx(.27/(2*TAN_V), rel=.08)     # no longer the class height (0.288)


def test_object_already_level_gets_one_deliberate_vertical_move_before_the_approach():
    planner = ObjectPlanner(ObjectConfig(label="bottle"))
    lens = .85+.60*math.tan(TILT)
    decision = found(planner, view(1.8, lens, .85, .27))
    assert decision.reason == "measure_range" and check_command(decision.command)[0] in ("up", "down")


def test_tape_measured_height_needs_no_measuring_move():
    planner = ObjectPlanner(ObjectConfig(label="bottle", object_height_m=.27))
    decision = found(planner, view(1.8, .85+.60*math.tan(TILT), .85, .27))
    assert decision.reason == "approach" and decision.command.startswith("forward ")


def test_forward_step_measures_the_size_from_the_growth_of_the_box():
    config = ObjectConfig(label="bottle", object_height_m=.22)         # believed 22 cm, really 27
    planner = ObjectPlanner(config)
    lens = .85+.60*math.tan(TILT)
    decision = found(planner, view(1.8, lens, .85, .27))
    verb, value = check_command(decision.command)
    assert verb == "forward"
    planner.applied(decision.command, "ok")
    planner.decide(view(1.8-config.move_scale*value/100, lens, .85, .27))
    source, k, _ = planner.size.report()["samples"][-1]
    assert source == "forward" and k == pytest.approx(.27/(2*TAN_V), rel=.03)


def test_forward_steps_are_shorter_while_the_size_is_uncertain():
    def first_step(sd):
        planner = ObjectPlanner(ObjectConfig(label="bottle", object_height_m=.27, known_sd=sd, max_probes=0))
        return check_command(found(planner, view(1.5, .85+.60*math.tan(TILT), .85, .27)).command)[1]
    assert first_step(.30) < first_step(.05)


def test_forward_tof_is_used_on_the_object_and_ignored_on_the_background():
    lens = .85+.60*math.tan(TILT)
    for tof, used in ((1.15, False), (.95, True), (.70, True)):
        planner = ObjectPlanner(ObjectConfig(label="bottle", object_height_m=.27))
        found(planner, view(.90, lens, .85, .27, tof=tof))
        assert planner.tof_used is used
        assert planner.range_m == pytest.approx(tof if used else .90, abs=.01)
        assert planner.box_range_m == pytest.approx(.90, abs=.01)


def test_forward_tof_beside_the_object_is_not_its_range():
    planner = ObjectPlanner(ObjectConfig(label="bottle", object_height_m=.27, center_x=.2))
    found(planner, view(.90, .85+.60*math.tan(TILT), .85, .27, cx=.65, tof=.70))
    assert not planner.tof_used


def test_no_command_ever_strafes_or_sweeps():
    from objectpilot.objectsim import run_episode
    for seed in (60000, 60007):
        result, log = run_episode(seed, keep_log=True)
        assert result["outcome"] == "arrived"
        verbs = {entry["command"].split()[0] for entry in log if entry["command"]}
        assert verbs <= {"cw", "ccw", "up", "down", "forward", "back"}
        assert {entry["phase"] for entry in log} <= {"search", "face", "final"}


def test_arrival_needs_three_hovers_at_the_stand_off():
    planner = ObjectPlanner(ObjectConfig(label="bottle", object_height_m=.27))
    obs = view(.61, .85+.60*math.tan(TILT), .85, .27)
    reasons = [found(planner, obs).reason]+[planner.decide(obs).reason for _ in range(2)]
    assert reasons == ["arrival_hold", "arrival_hold", "arrived"] and planner.outcome == "arrived"


def test_too_near_by_the_box_backs_off_without_a_tof_reading():
    planner = ObjectPlanner(ObjectConfig(label="bottle", object_height_m=.27))
    decision = found(planner, view(.38, .85+.60*math.tan(TILT), .85, .27))
    assert decision.command.startswith("back ")


def test_large_object_stops_where_its_box_fills_the_set_share_of_the_frame():
    config = ObjectConfig()
    assert stop_range(2., .10, config) == config.stand_off_m           # a bottle: the stand-off
    assert stop_range(2., .40, config) == pytest.approx(2*.40/config.max_box_h)
    planner = ObjectPlanner(ObjectConfig(label="backpack", object_height_m=.50))
    found(planner, view(1.6, 1.0, .85, .50, width_m=.30))
    assert planner.goal_m == pytest.approx(.50/(2*TAN_V)/config.max_box_h, rel=.03) and planner.goal_m > 1.


def test_object_on_the_floor_is_approached_only_as_far_as_its_foot_stays_in_frame():
    config = ObjectConfig()
    goal, lens = fit_height(config.stand_off_m, .11, 0., .22, config, TAN_V)
    assert lens == config.min_height_cm/100 and 1.0 < goal < 1.3
    foot_row = .5+math.tan(math.atan2(lens+config.level_tol_m, goal)-TILT)/(2*TAN_V)
    assert foot_row == pytest.approx(.5+config.view_edge, abs=.005)
    planner = ObjectPlanner(ObjectConfig(label="bottle", object_height_m=.22))
    found(planner, view(1.6, .62, .11, .22))
    assert planner.goal_m == pytest.approx(goal, abs=.06)


def test_object_above_the_flight_heights_is_out_of_reach():
    config = ObjectConfig()
    assert fit_height(config.stand_off_m, 1.0, .9, 1.1, config, TAN_V) == pytest.approx(
        (config.stand_off_m, 1.0+config.stand_off_m*math.tan(TILT)))
    goal, lens = fit_height(config.stand_off_m, 2.3, 2.2, 2.4, config, TAN_V)
    assert lens == config.max_height_cm/100 and goal > config.max_goal_m
    planner = ObjectPlanner(ObjectConfig(label="bottle", object_height_m=.22))
    assert found(planner, view(2.4, 1.90, 2.3, .22)).outcome == "target_out_of_reach"   # already at the top height


def test_floor_bounds_the_range_of_an_object_seen_from_above():
    # A bottle on the floor, believed 30% taller than it is: the box alone puts it 30% too far.
    planner = ObjectPlanner(ObjectConfig(label="bottle", object_height_m=.286))
    found(planner, view(1.5, .90, .11, .22))
    assert planner.box_range_m == pytest.approx(1.95, abs=.03) and planner.floor_used
    assert planner.range_m == pytest.approx(1.5, abs=.05)
    # On a table its foot is well above the floor, and the bound says nothing.
    planner = ObjectPlanner(ObjectConfig(label="bottle", object_height_m=.22))
    found(planner, view(1.5, 1.10, .86, .22))
    assert not planner.floor_used and planner.range_m == pytest.approx(1.5, abs=.03)


def test_lost_close_to_the_object_backs_off_instead_of_turning_away():
    planner = ObjectPlanner(ObjectConfig(label="bottle", object_height_m=.27))
    found(planner, view(.75, .85+.60*math.tan(TILT), .85, .27))
    nothing = StepObservation(None, 0., None, 0., None, 100*(.85+.60*math.tan(TILT)))
    reasons = []
    while len(reasons) < 6 and not (reasons and reasons[-1] == "lost_close_back_off"):
        decision = planner.decide(nothing)
        reasons.append(decision.reason)
        if decision.command:
            planner.applied(decision.command, "ok")
    assert reasons[-1] == "lost_close_back_off" and "reacquire" not in reasons

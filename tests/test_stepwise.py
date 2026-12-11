import math

import pytest

from objectpilot.stepsim import Noise, evaluate, main, run_episode, stand_check
from objectpilot.stepwise import (StepConfig, StepObservation, StepPlanner, check_command,
                                  fit_wall_normal, summarize)


def obs(box=(.5, .5, .2, .4), tof=None, yaw=None, conf=None, height=None):
    return StepObservation(box, 1. if box else 0., tof, yaw, conf, height)


def free(**fields):
    return StepPlanner(StepConfig(free_height=True, **fields))


def test_commands_respect_sdk_ranges():
    assert check_command("forward 20") == ("forward", 20)
    assert check_command("ccw 360") == ("ccw", 360)
    for bad in ("forward 19", "left 501", "cw 0", "cw 361", "go 20 0 0 10", "rc 0 10 0 0", "back"):
        with pytest.raises(ValueError):
            check_command(bad)


def test_summarize_uses_medians_and_requires_half_the_frames():
    frames = [[("cup", .4, .5, .1, .2, .9), ("bag", .9, .5, .1, .2, .95)], [("cup", .6, .5, .1, .2, .8)],
              [("cup", .5, .5, .1, .4, .7)], []]
    o = summarize(frames, [1.02, None, 1.04, 1.06], "cup")
    assert o.box == pytest.approx((.5, .5, .1, .2)) and o.seen == .75
    assert o.tof == pytest.approx(1.02)                     # median 1.04 minus the 2 cm bench offset
    assert summarize(frames, [None, None, 1.0], "bottle").box is None
    assert summarize(frames, [None, None, 1.0], "cup").tof is None


def test_wall_normal_fit_recovers_heading_and_distance():
    points = [(h, .8/math.cos(math.radians(h-7))) for h in (-10, 0, 10, 20, 30)]
    normal, distance = fit_wall_normal(points, 10)
    assert normal == pytest.approx(7, abs=.3) and distance == pytest.approx(.8, abs=.005)


def test_camera_model_matches_the_cup_stand_clips():
    for row in stand_check():
        assert row["h_model"] == pytest.approx(row["h_measured"], rel=.06)
        assert row["w_model"] == pytest.approx(row["w_measured"], rel=.15)


def test_search_turns_in_overlapping_steps_then_gives_up():
    planner = StepPlanner()
    commands = [planner.decide(obs(box=None)).command for _ in range(12)]
    assert commands == ["cw 30"]*12              # 30 degree steps: a target is within 15 degrees of a view center
    for command in commands:
        planner.applied(command, "ok")
    assert planner.decide(obs(box=None)).outcome == "not_found"


def test_box_offset_becomes_a_yaw_angle():
    planner = StepPlanner()
    decision = planner.decide(obs(box=(.75, .5, .05, .1)))
    # ex = 0.25 with a 54 degree FOV: atan(2 * 0.25 * tan 27 deg) = 14 degrees clockwise.
    assert decision.command == "cw 14"


def test_far_target_is_approached_in_large_steps_and_close_one_in_small_steps():
    assert StepPlanner().decide(obs(box=(.5, .4, .05, .12))).command == "forward 50"
    assert StepPlanner().decide(obs(box=(.5, .4, .1, .24))).command == "forward 25"


def test_short_forward_correction_backs_off_first():
    planner = StepPlanner(StepConfig(square=False))
    planner.phase = "final"
    assert planner.decide(obs(tof=.75)).command == "back 20"
    assert planner.decide(obs(tof=.95)).command == "forward 30"


def test_too_close_always_backs_off():
    planner = StepPlanner()
    planner.phase = "final"
    assert planner.decide(obs(tof=.42)).command == "back 20"


def test_squared_planner_strafes_toward_the_box():
    planner = StepPlanner()
    planner.phase, planner.squared, planner.perp_m = "center", True, .9
    decision = planner.decide(obs(box=(.3, .5, .1, .3), tof=.9))
    assert decision.command.startswith("left ")
    assert int(decision.command.split()[1]) <= 40


def test_drift_past_tof_range_steps_closer_only_if_the_box_did_not_grow():
    def squared_final():
        planner = StepPlanner()
        planner.phase, planner.squared, planner.verified, planner.perp_m = "final", True, True, 1.1
        planner.decide(obs(box=(.5, .5, .1, .28), tof=1.10))      # last reading: 1.10 m, box 0.28 tall
        return planner

    planner = squared_final()
    assert planner.decide(obs(box=(.5, .5, .1, .27))).reason == "range_missing"
    assert planner.decide(obs(box=(.5, .5, .1, .27))).command == "forward 20"
    closer = squared_final()
    for _ in range(4):
        decision = closer.decide(obs(box=(.5, .5, .1, .34)))   # box grew: closer, not beyond range
        assert decision.command is None
    assert decision.outcome == "range_unavailable"


def test_target_lost_inside_the_stand_off_backs_off_before_turning():
    planner = StepPlanner()
    planner.phase, planner.squared, planner.verified, planner.perp_m = "final", True, True, .5
    assert planner.decide(obs(box=None, tof=.48)).command == "back 20"
    assert planner.decide(obs(box=None, tof=.62)).command == "back 20"
    third = planner.decide(obs(box=None, tof=.82))          # beyond the stand-off: the usual wait and turn
    assert third.command is None and third.reason == "target_missing"


def test_failed_command_is_sent_again():
    planner = StepPlanner()
    first = planner.decide(obs(box=(.75, .5, .05, .1))).command
    planner.applied(first, "error")
    assert planner.decide(obs(box=(.75, .5, .05, .1))).command == first


def test_noise_free_oblique_start_ends_square_in_front_of_the_print():
    quiet = Noise(move_scale_sd=0, move_cross_sd=0, yaw_scale_sd=0, yaw_sd_deg=0, move_heading_sd_deg=0,
                  fail_prob=0, hover_sd_m=0, pixel_sd=0, size_sd=0, tof_sd_m=0, tof_dropout=0, imu_drift_deg=0)
    for seed in (60002, 60024):            # 26 and 49 degrees off the wall normal
        result = run_episode(seed, noise=quiet)
        assert result["outcome"] == "arrived" and result["squared"] and result["success"]
        assert abs(result["perpendicular_m"]-.65) < .05
        if seed == 60002:
            assert abs(result["heading_error_deg"]) < 3 and abs(result["lateral_m"]) < .05
        # 60024, with the SDK-stream camera (boxes 25% smaller than in the app recordings the box
        # thresholds were chosen on): the blind approach ends 0.6 m from the wall at 49 degrees, the
        # sweep reaches its 70 degree limit one step past the minimum and the fit is 5 degrees off.


def test_square_up_beats_yaw_only_without_clearance_violations():
    seeds = range(60000, 60060)
    square, yaw_only = evaluate("square", seeds), evaluate("no_square", seeds)
    assert all(r["min_clearance_m"] >= .40 for r in square)
    assert sum(r["success"] for r in square)/len(seeds) >= .85
    assert sum(r["success"] for r in yaw_only) < sum(r["success"] for r in square)/2


def test_cli_refuses_controller_seed_ranges(tmp_path):
    with pytest.raises(SystemExit):
        main(["--episodes", "5", "--seed", "59998", "--out", str(tmp_path/"x")])


def test_weak_search_candidate_is_centered_then_confirmed_or_rejected():
    planner = StepPlanner()
    edge = obs(box=(.85, .3, .07, .12), conf=.30)           # small cup at the frame edge, below 0.45
    assert planner.decide(edge).reason == "search_candidate" and planner.decide(edge).command.startswith("cw ")
    centered_weak = obs(box=(.5, .3, .07, .12), conf=.30)
    assert [planner.decide(centered_weak).command for _ in range(2)] == ["forward 40", "forward 40"]  # small: approach
    assert planner.decide(centered_weak).reason == "search_candidate"        # then a centered look: wait
    assert planner.decide(centered_weak).command == "cw 30"                  # still weak: rejected, search on
    large_weak = StepPlanner()
    assert large_weak.decide(obs(box=(.5, .3, .2, .3), conf=.30)).reason == "search_candidate"   # no approach
    confirmed = StepPlanner()
    assert confirmed.decide(obs(box=(.5, .3, .07, .12), conf=.6)).phase == "face"


def test_turn_shortfall_is_learned_from_the_state_yaw():
    planner = StepPlanner()
    yaw = 0.
    for _ in range(3):                                     # each 30 degree search turn achieves 28
        decision = planner.decide(obs(box=None, yaw=yaw))
        planner.applied(decision.command, "ok")
        yaw += int(decision.command.split()[1])-2
    assert planner.decide(obs(box=None, yaw=yaw)).command == "cw 32"


def test_hold_hysteresis_keeps_a_hold_that_drifts_slightly():
    planner = StepPlanner()
    planner.phase, planner.squared, planner.verified, planner.perp_m = "final", True, True, .65
    planner.normal_heading = planner.heading = 0.
    assert planner.decide(obs(box=(.5, .5, .2, .4), tof=.69, yaw=0.)).reason == "arrival_hold"
    # 6 cm long: outside 5 cm, inside 5 cm x 1.4 while holding.
    assert planner.decide(obs(box=(.5, .5, .2, .4), tof=.71, yaw=0.)).reason == "arrival_hold"


def test_no_strafe_inside_the_strafe_clearance():
    planner = StepPlanner()
    planner.phase, planner.squared, planner.perp_m = "center", True, .55
    decision = planner.decide(obs(box=(.6, .5, .2, .4), tof=.55))       # about 5.6 cm to the right
    assert decision.reason == "clear_before_strafe" and decision.command.startswith("back ")


def test_forward_step_stays_clear_even_if_it_overshoots_by_30_percent():
    planner = StepPlanner()
    step = planner._safe_forward_m(.94)
    assert .94-1.3*step >= planner.c.minimum_m+.03-1e-9
    planner.phase, planner.squared, planner.perp_m = "final", True, .94
    command = planner.decide(obs(box=(.5, .5, .2, .3), tof=.94)).command
    assert command.startswith("forward ") and int(command.split()[1])/100 <= step+.005


def test_summarize_passes_the_height_through():
    assert summarize([[("cup", .5, .5, .1, .2, .9)]], [1.0], "cup", height_cm=132.).height_cm == 132.


def test_free_height_search_turns_once_on_each_level_then_gives_up():
    planner = free()
    assert [planner.decide(obs(box=None, height=168.)).command for _ in range(12)] == ["cw 30"]*12
    down = planner.decide(obs(box=None, height=168.))
    assert (down.command, down.reason) == ("down 58", "search_level")       # to the 110 cm level
    assert planner.decide(obs(box=None, height=131.)).command == "down 21"    # the move fell short
    assert [planner.decide(obs(box=None, height=112.)).command for _ in range(12)] == ["cw 30"]*12
    assert planner.decide(obs(box=None, height=112.)).outcome == "not_found"
    fixed = StepPlanner()
    assert [fixed.decide(obs(box=None, height=168.)).command for _ in range(12)] == ["cw 30"]*12
    assert fixed.decide(obs(box=None, height=168.)).outcome == "not_found"   # fixed height: one level


def test_free_height_levels_on_the_box_before_stepping_forward():
    # Far print high in the image: range 0.246/0.12 = 2.05 m, 5.5 degrees above the horizon.
    # Lens 13 cm above the print at the 0.65 m stand-off: climb 0.13 + 0.20 = 33 cm.
    high = free().decide(obs(box=(.5, .1, .05, .12), height=140.))
    assert (high.command, high.reason, high.phase) == ("up 33", "level", "face")
    assert free().decide(obs(box=(.5, .9, .05, .12), height=140.)).command == "down 60"   # 98 cm lower: split
    # Not yaw-centered yet: the turn comes first.
    assert free().decide(obs(box=(.8, .1, .05, .12), height=140.)).command.startswith("cw ")
    # Level for its range (12 cm tolerance at 2 m): approach as with a fixed height.
    assert free().decide(obs(box=(.5, .27, .05, .12), height=140.)).command == "forward 50"
    # The fixed-height planner keeps its single 20 cm rule.
    assert StepPlanner().decide(obs(box=(.5, .1, .05, .12), height=140.)).command == "up 20"


def test_free_height_small_corrections_overshoot_and_stay_inside_the_height_limits():
    planner = free()
    planner.phase = "final"
    # ToF 0.9 m, box 0.1 below the center: 12 cm too high. Below the 20 cm SDK minimum: 32 down, 20 up.
    assert planner.decide(obs(box=(.5, .6, .2, .28), tof=.9, height=100.)).command == "down 32"
    assert planner.decide(obs(box=(.5, .9, .2, .28), tof=.9, height=70.)).command == "up 20"       # queued
    low = free()
    low.phase = "final"
    assert low.decide(obs(box=(.5, .6, .2, .28), tof=.9, height=75.)).command == "up 20"         # no room below 60
    assert low.decide(obs(box=(.5, .4, .2, .28), tof=.9, height=93.)).command == "down 32"
    floor = free()
    floor.phase = "final"
    blocked = floor.decide(obs(box=(.5, .6, .2, .28), tof=.9, height=62.))      # 2 cm of room: no vertical move
    assert blocked.command.split()[0] not in ("up", "down") and floor.height_limited
    for height in (60., 100., 190.):
        for cy in (.05, .3, .5, .7, .95):
            decision = free().decide(obs(box=(.5, cy, .05, .12), height=height))
            verb, value = decision.command.split()
            end = height+int(value)*{"up": 1, "down": -1}.get(verb, 0)
            assert 60 <= end <= 190, (height, cy, decision.command)


def test_free_height_holds_arrival_only_when_the_print_is_centered_vertically():
    def final():
        planner = free()
        planner.phase, planner.squared, planner.verified, planner.perp_m = "final", True, True, .65
        planner.normal_heading = planner.heading = 0.
        return planner

    assert final().decide(obs(box=(.5, .5, .2, .4), tof=.65, yaw=0., height=120.)).reason == "arrival_hold"
    off = final().decide(obs(box=(.5, .66, .2, .4), tof=.65, yaw=0., height=120.))   # 8 cm too high
    assert off.reason == "level" and off.command.startswith("down ")
    # A box cut at the top edge reads lower than the print is: climb at least 20 cm.
    assert final().decide(obs(box=(.5, .2, .2, .4), tof=.65, yaw=0., height=120.)).command == "up 20"
    # Inside the planner minimum + 10 cm no vertical move is made.
    near = final().decide(obs(box=(.5, .66, .2, .4), tof=.47, yaw=0., height=120.))
    assert near.command is None or near.command.split()[0] not in ("up", "down")


def test_free_height_arrives_level_with_prints_between_60_and_175_cm():
    seeds = range(60000, 60060)
    rows = evaluate("free_height", seeds)
    assert sum(r["success"] for r in rows)/len(seeds) >= .85
    assert len({round(r["target_height_m"], 1) for r in rows}) >= 8          # heights really vary
    arrived = [r for r in rows if r["outcome"] == "arrived"]
    assert all(abs(r["height_error_m"]) <= .08 for r in arrived)
    assert min(r["min_height_m"] for r in rows) >= .45 and max(r["max_height_m"] for r in rows) <= 2.05
    # A camera tilt 3 degrees off the planner's value still arrives level: the box closes the loop.
    wrong = evaluate("free_height_tilt_wrong_3deg", seeds)
    assert sum(r["success"] for r in wrong)/len(seeds) >= .8


def test_summarize_keeps_a_glimpse_when_the_label_is_in_too_few_frames():
    frames = [[("cup", .56, .34, .06, .10, .28)], [], [("cup", .58, .36, .06, .12, .54)], [], [], []]
    o = summarize(frames, [], "cup")                         # November 24, 2.3 m: the cup in 2 of 6 frames
    assert o.box is None and o.seen == pytest.approx(1/3) and o.glimpse == pytest.approx((.57, .35, .06, .11))
    assert summarize([frames[0], frames[2]], [], "cup").glimpse is None      # a box is not a glimpse
    assert summarize([[], []], [], "cup").glimpse is None


def test_search_looks_again_at_a_glimpse_and_approaches_it_when_it_shows_twice():
    planner = StepPlanner(StepConfig(glimpse=True))
    side = StepObservation(None, 1/3, None, glimpse=(.8, .35, .06, .10))
    centered = StepObservation(None, 1/3, None, glimpse=(.5, .35, .06, .10))
    first = planner.decide(side)
    assert first.reason == "search_glimpse" and first.command.startswith("cw ")      # turn to it
    again = planner.decide(centered)
    assert (again.command, again.reason) == ("forward 40", "candidate_approach")      # twice running: a weak candidate
    assert planner.decide(obs(box=None)).command == "cw 30"                           # gone: search on
    look = planner.decide(centered)
    assert (look.command, look.reason) == (None, "search_glimpse")                    # centered already: look again
    assert planner.decide(obs(box=(.5, .35, .07, .12), conf=.6)).phase == "face"
    assert StepPlanner().decide(side).command == "cw 30"                              # flown default: not used


def test_search_turn_makes_up_for_a_turn_that_ended_somewhere_else():
    # December 9, runs/track-10: `ccw 30` turned 93 degrees (state yaw 7 to -86). The next view belongs
    # 30 degrees right of the start, at yaw 37, not 60 degrees right of wherever the aircraft ended.
    planner = StepPlanner(StepConfig(search_both_sides=True))
    assert planner.decide(obs(box=None, yaw=7.)).command == "ccw 30"
    planner.applied("ccw 30", "ok")
    assert planner.decide(obs(box=None, yaw=-86.)).command == "cw 123"
    planner.applied("cw 123", "ok")
    assert planner.decide(obs(box=None, yaw=37.)).command == "cw 30"          # on the grid again
    # A turn that fell short is made up the same way, and one that went too far in its own direction is turned back.
    short = StepPlanner()
    assert short.decide(obs(box=None, yaw=0.)).command == "cw 30"
    short.applied("cw 30", "ok")
    assert short.decide(obs(box=None, yaw=10.)).command == "cw 50"
    far = StepPlanner()
    assert far.decide(obs(box=None, yaw=0.)).command == "cw 30"
    far.applied("cw 30", "ok")
    assert far.decide(obs(box=None, yaw=100.)).command == "ccw 40"            # the view at 60 degrees
    # A turn the aircraft refused is sent again first, and is not counted as missed.
    refused = StepPlanner()
    assert refused.decide(obs(box=None, yaw=0.)).command == "cw 30"
    refused.applied("cw 30", "error")
    again = refused.decide(obs(box=None, yaw=0.))
    assert (again.command, again.reason) == ("cw 30", "queued")
    refused.applied("cw 30", "ok")
    assert refused.decide(obs(box=None, yaw=30.)).command == "cw 30"
    # Without IMU yaw nothing is measured, and the steps are the fixed ones.
    blind = StepPlanner()
    assert [blind.decide(obs(box=None)).command for _ in range(3)] == ["cw 30"]*3


def test_a_look_at_a_candidate_between_two_search_turns_is_not_made_up_for():
    planner = StepPlanner()
    assert planner.decide(obs(box=None, yaw=0.)).command == "cw 30"
    planner.applied("cw 30", "ok")
    edge = obs(box=(.8, .3, .07, .12), yaw=25., conf=.30)                     # the turn fell 5 degrees short
    look = planner.decide(edge)
    assert look.reason == "search_candidate" and look.command.startswith("cw ")
    planner.applied(look.command, "ok")
    yaw = 25.+int(look.command.split()[1])
    # From where it looked, as before: 30 degrees and the learned shortfall of 2.5, not the 5 degrees missed as well.
    assert planner.decide(obs(box=None, yaw=yaw)).command == "cw 32"


def test_search_looks_to_both_sides_of_the_start_view_first():
    planner = StepPlanner(StepConfig(search_both_sides=True))
    commands = [planner.decide(obs(box=None)).command for _ in range(11)]
    assert commands == ["ccw 30", "cw 60"]+["cw 30"]*9       # views at 0, -30, 30, 60 ... 300: twelve, none twice
    assert planner.decide(obs(box=None)).outcome == "not_found"
    levels = free(search_both_sides=True)
    assert [levels.decide(obs(box=None, height=168.)).command for _ in range(11)] == ["ccw 30", "cw 60"]+["cw 30"]*9
    assert levels.decide(obs(box=None, height=168.)).command == "down 58"
    assert [levels.decide(obs(box=None, height=112.)).command for _ in range(11)] == ["cw 30"]*11   # on from there
    assert levels.decide(obs(box=None, height=112.)).outcome == "not_found"


def test_far_away_one_long_step_replaces_several_short_ones():
    def step(box, seen=1., **fields):
        planner = StepPlanner(StepConfig(**fields))
        return planner.decide(StepObservation(box, seen, None, conf=.8))

    far = dict(far_step_max_m=1.0)
    long = step((.5, .5, .057, .0864), **far)                # December 3, 2.55 m: 0.246/0.0864 = 2.85 m
    assert (long.command, long.reason) == ("forward 100", "approach_far")
    assert step((.5, .5, .09, .135), **far).command == "forward 62"          # 1.82 m: to 1.20 m, where ToF takes over
    assert step((.5, .5, .11, .16), **far).command == "forward 40"           # 1.54 m: the usual step is longer
    assert step((.5, .5, .057, .0864)).command == "forward 50"               # as flown
    assert step((.5, .5, .057, .0864), seen=.67, **far).command == "forward 50"      # not in every frame
    assert step((.5, .5, .057, .0864), label="bottle", **far).command == "forward 50"    # size_k is the cup print's
    assert step((.02, .5, .04, .0864), center_x_far=.6, **far).command == "forward 50"   # cut by the left edge
    learned = StepPlanner(StepConfig(**far))
    learned.move_scales = [.8, .8, .8]                       # moves fall 20% short: still at most a 100 cm command
    assert learned.decide(StepObservation((.5, .5, .057, .0864), 1., None, conf=.8)).command == "forward 100"


def test_far_away_centering_and_levelling_are_coarse():
    off_center = StepObservation((.58, .5, .057, .0864), 1., None, conf=.8)          # 4 degrees off the image center
    assert StepPlanner().decide(off_center).reason == "face_target"
    assert StepPlanner(StepConfig(center_x_far=.10)).decide(off_center).reason == "approach"
    near = StepObservation((.58, .5, .2, .30), 1., .9, conf=.8)                      # with ToF range: fine centering
    assert StepPlanner(StepConfig(center_x_far=.10)).decide(near).reason == "face_target"
    high = StepObservation((.48, .398, .086, .13), 1., None, conf=.8, height_cm=111.)   # December 3: 13 cm high at 1.9 m
    flown = dict(stand_off_m=.50, minimum_m=.35)
    assert [free(**flown).decide(high).command, free(**flown).decide(high).reason] == ["down 33", "level"]   # then up 20
    assert free(level_range_tol_far=.12, **flown).decide(high).reason == "approach"
    way_high = StepObservation((.5, .575, .055, .079), 1., None, conf=.8, height_cm=168.)
    assert free(level_range_tol_far=.12, **flown).decide(way_high).command == "down 60"   # far off: still levelled

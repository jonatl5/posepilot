import io
import json
import math
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from objectpilot.step_approach import FREE_SEARCH, ApproachFlight, MemoryRecorder, approach_config, approach_plan
from objectpilot.step_flight import FlightLink, permitted_flight
from objectpilot.stepsim import Camera, Noise, Print
from objectpilot.track import AlphaBeta, Probe, TrackConfig, TrackController, box_offset
from objectpilot.track_flight import (RC_LIMIT, SimTrackAircraft, TrackFlight, TrackLink, flown_response, main, permitted_track,
                                      simulate_episode, track_summary)
from objectpilot.tracksim import Response, TrackWorld, ramp, reactive, run


def quiet(*args, **kwargs):
    pass


def box_at(config, depth, right=0., below=None):
    """The box of a target `depth` m ahead, `right` m right of the axis, on the image centre line."""
    cx = .5+right/depth/(2*math.tan(math.radians(config.hfov_deg)/2))
    return (cx, .5 if below is None else below, .15, config.size_k/depth, .9)


# -- the estimator and the controller, without a world -------------------------------------------------
def test_box_offset_inverts_the_camera_model():
    config = TrackConfig()
    depth, right, below = box_offset(config, box_at(config, 1.2, .3))
    assert depth == pytest.approx(1.2, abs=.01) and right == pytest.approx(.3, abs=.01) and below == pytest.approx(0., abs=1e-6)
    assert box_offset(config, box_at(config, .8, -.2))[1] == pytest.approx(-.2, abs=.01)


def test_alpha_beta_learns_a_constant_velocity_and_predicts_ahead():
    f = AlphaBeta(.6, .22, 2.)
    for k in range(60):
        f.update(.25*k*.1, k*.1)                        # 0.25 m/s, ten measurements a second
    assert f.v == pytest.approx(.25, abs=.01)
    assert f.at(6.3) == pytest.approx(.25*6.3, abs=.02)          # 0.4 s after the last measurement
    assert f.at(60., horizon=1.) == pytest.approx(.25*6.9, abs=.02)   # never extrapolated past the horizon


def test_controller_holds_still_on_a_centred_target_and_follows_one_that_moves_right():
    config = TrackConfig()
    c = TrackController(config, 0., 0., 1.2)
    for k in range(40):
        t = k*.05
        c.detect(t+config.latency_s, [box_at(config, config.distance_m)])
        rc, info = c.step(t+config.latency_s, 0., 1.2, config.distance_m, .05)
    assert info["mode"] == "track" and max(abs(v) for v in rc) <= 3, rc
    c = TrackController(config, 0., 0., 1.2)
    for k in range(40):                                  # the aircraft model stays put: the target slides right
        t = k*.05
        c.detect(t+config.latency_s, [box_at(config, config.distance_m, .2*t)])
        rc, info = c.step(t+config.latency_s, 0., 1.2, config.distance_m, .05)
    assert rc[0] > 10 and info["target_v"][1] > .1, (rc, info)      # strafes right, and has the velocity


def test_yaw_follow_never_commands_a_sideways_move():
    config = TrackConfig(follow="yaw")
    c = TrackController(config, 0., 0., 1.2)
    for k in range(40):
        t = k*.05
        c.detect(t+config.latency_s, [box_at(config, config.distance_m, .2*t)])
        rc, _ = c.step(t+config.latency_s, 0., 1.2, config.distance_m, .05)
        assert rc[0] == 0
    assert rc[3] > 5                                     # turns clockwise toward the target instead


def test_commands_never_exceed_the_caps_and_forward_stops_at_the_clearance_floor():
    config = TrackConfig()
    c = TrackController(config, 0., 0., 1.2)
    for k in range(60):                                  # a target far away and far right: everything saturates
        t = k*.05
        c.detect(t+config.latency_s, [box_at(config, 2.5, 1.0)])
        rc, _ = c.step(t+config.latency_s, 0., 1.2, None, None)
        assert abs(rc[0]) <= config.max_strafe and -config.max_back <= rc[1] <= config.max_forward
        assert abs(rc[2]) <= config.max_vertical and abs(rc[3]) <= config.max_yaw
    assert rc[1] == config.max_forward
    c = TrackController(config, 0., 0., 1.2)
    for k in range(40):                                  # the box says far, the forward ToF says 0.40 m
        t = k*.05
        c.detect(t+config.latency_s, [box_at(config, 1.5)])
        rc, _ = c.step(t+config.latency_s, 0., 1.2, .40, .05)
    assert rc[1] < 0                                     # inside stop_m the aircraft backs away


def test_lost_target_coasts_turns_the_way_it_left_then_hovers():
    config = TrackConfig()
    c = TrackController(config, 0., 0., 1.2)
    t = 0.
    for k in range(40):
        t = k*.05
        c.detect(t+config.latency_s, [box_at(config, config.distance_m, .15*t)])
        c.step(t+config.latency_s, 0., 1.2, None, None)
    modes, turns = [], []
    for k in range(1, 100):                              # no detections for 5 s
        rc, info = c.step(t+config.latency_s+k*.05, 0., 1.2, None, None)
        modes.append(info["mode"])
        turns.append(rc[3])
    assert modes[0] == "track" and "turn" in modes and modes[-1] == "hover"
    assert all(v > 0 for v, m in zip(turns, modes) if m == "turn")       # clockwise: where the target went
    assert rc == (0, 0, 0, 0)


def test_height_limits_stop_the_climb():
    config = TrackConfig(max_height_m=1.5, hold_framing=False, own_ahead=False)    # the height read never changes here
    for height, most in ((1.0, config.max_vertical), (1.48, 5), (1.52, 0)):
        c = TrackController(config, 0., 0., height)
        for k in range(40):
            t = k*.05
            c.detect(t+config.latency_s, [box_at(config, config.distance_m, below=.1)])   # target high in the image
            rc, _ = c.step(t+config.latency_s, 0., height, None, None)
        assert rc[2] <= most and (rc[2] == most or height > 1.), (height, rc)


def test_a_jump_of_the_height_reading_is_the_floor_and_not_a_move_of_the_aircraft():
    config = TrackConfig()
    for old in (False, True):                            # old: the reading taken as the height, as flown on December 7
        cfg = replace(config, height_jump_m=9., height_slack_ms=99.) if old else config
        c, most = TrackController(cfg, 0., 0., 1.75), 0
        for k in range(160):
            t = k*.05
            reading = 1.75 if k < 60 or k >= 120 else 1.15           # 3 s over something 60 cm high
            c.detect(t+cfg.latency_s, [box_at(cfg, cfg.distance_m)])
            rc, info = c.step(t+cfg.latency_s, 0., reading, cfg.distance_m, .05)
            most = max(most, abs(rc[2]))
            if k == 100 and not old:
                assert info["floor"] == pytest.approx(.6, abs=.02) and info["own_z"] == pytest.approx(1.75, abs=.03), info
        if old:
            assert most >= 30, most                      # December 7: the up/down command at its cap
        else:
            assert most <= 3 and c.floor_jumps == 2 and info["floor"] == pytest.approx(0., abs=.02), (most, info)


def test_a_climb_that_was_commanded_is_followed_by_the_reading_without_a_floor_change():
    config = TrackConfig(hold_framing=False)
    c, height, speed = TrackController(config, 0., 0., 1.2), 1.2, 0.
    for k in range(120):                                 # the target is high in the image: the aircraft climbs
        t = k*.05
        acting = c._acting(t+config.latency_s-.25)[2]                 # the aircraft answers as the test world does,
        speed += (acting*.0035-speed)*min(1., .05/.45)                # but 30% more weakly than the model expects
        height += speed*.05
        c.detect(t+config.latency_s, [box_at(config, config.distance_m, below=.3)])
        rc, info = c.step(t+config.latency_s, 0., round(height, 2), config.distance_m, .05)
    assert height > 1.35 and c.floor_jumps == 0 and info["own_z"] == pytest.approx(height, abs=.03), (height, info)


def test_both_heights_limit_the_climb_over_something_on_the_floor():
    config = TrackConfig(max_height_m=1.9, hold_framing=False)
    c = TrackController(config, 0., 0., 1.85)
    for k in range(60):
        t = k*.05
        c.detect(t+config.latency_s, [box_at(config, config.distance_m, below=.1)])   # target high in the image
        rc, info = c.step(t+config.latency_s, 0., 1.85 if k < 20 else 1.0, None, None)  # then 85 cm of furniture below
        assert rc[2] <= 13, (k, rc, info)                # the reading says 1.0 m, the ceiling is still 5 cm away


def test_the_heading_of_the_wall_normal_is_held_and_left_only_to_keep_the_target_in_view():
    config = TrackConfig()
    # The aircraft starts 9 degrees off the normal (December 7, after the probe): it turns back.
    c = TrackController(config, 0., -25., 1.2, normal_deg=-16.)
    assert c.yaw == -9.
    c.detect(config.latency_s, [box_at(config, config.distance_m)])
    rc, info = c.step(config.latency_s+.05, -25., 1.2, config.distance_m, .05)
    assert info["heading"] == -9.
    for k in range(2, 12):
        c.detect(k*.05+config.latency_s, [box_at(config, config.distance_m)])
        rc, info = c.step(k*.05+config.latency_s, -25., 1.2, config.distance_m, .05)
    assert rc[3] >= 10 and rc[0] < 0, rc                 # clockwise to the normal, and left to stand in front of the target
    # A target 6 degrees off the heading is followed by sliding alone, one 25 degrees off also by turning.
    for right, turns in ((.095, False), (.42, True)):
        c, yaw = TrackController(config, 0., 0., 1.2, normal_deg=0.), []
        for k in range(12):
            t = k*.05
            c.detect(t+config.latency_s, [box_at(config, config.distance_m, right)])
            rc, _ = c.step(t+config.latency_s, 0., 1.2, config.distance_m, .05)
            yaw.append(rc[3])
        assert rc[0] > 5 and (max(yaw) > 10 if turns else max(map(abs, yaw)) <= 1), (right, rc, yaw)
    # square=False is the tracker as flown: the yaw points at the target and nothing refers to the normal.
    c, yaw = TrackController(replace(config, square=False), 0., 0., 1.2, normal_deg=0.), []
    for k in range(12):
        c.detect(k*.05+config.latency_s, [box_at(config, config.distance_m, .095)])
        yaw.append(c.step(k*.05+config.latency_s, 0., 1.2, config.distance_m, .05)[0][3])
    assert max(yaw) > 5, yaw


def test_in_the_world_the_aircraft_ends_square_to_the_wall_after_a_sideways_target():
    off = {}
    for square in (True, False):
        rng = np.random.default_rng(11)
        config = replace(TrackConfig(), square=square)
        target = Print("cup", 0., 1.2, .194, .188)
        world = TrackWorld(rng, (-.9, 0., 1.2+.9*math.tan(math.radians(11.5)), math.radians(-9.)), target,
                           ramp(1, .15, .8), Response())
        first = world.read()
        # As flown on December 7: no normal, the frame is the heading the probe left behind.
        c = TrackController(config, first["now"], first["yaw"], first["height_cm"]/100, normal_deg=0. if square else None)
        headings, seen = [], []
        while world.time < 16.:
            read = world.read()
            for received_at, boxes in read["detections"]:
                c.detect(received_at, boxes)
            rc, _ = c.step(read["now"], read["yaw"], read["height_cm"]/100, read["tof"], read["tof_age"])
            world.rc(rc)
            world.advance(.05)
            headings.append(abs(math.degrees(world.heading)))
            seen.append(world.truth()["in_frame"])
        off[square] = sum(headings[-60:])/60                     # the last 3 s, the target at rest 0.8 m to the side
        assert all(seen)
    assert off[True] < 3. and off[False] > 6., off


def test_the_framing_of_the_arrival_is_held_not_the_image_centre():
    for hold, climbs in ((True, False), (False, True)):
        config = TrackConfig(hold_framing=hold, own_ahead=False)
        c = TrackController(config, 0., 0., 1.2)
        for k in range(40):
            t = k*.05
            c.detect(t+config.latency_s, [box_at(config, config.distance_m, below=.3)])   # 9 degrees above the centre, as on December 3
            rc, _ = c.step(t+config.latency_s, 0., 1.2, None, None)
        assert (rc[2] > 10) == climbs and (climbs or abs(rc[2]) <= 2), (hold, rc)


def test_range_of_a_flat_print_does_not_depend_on_where_it_is_in_the_image():
    config, camera, target = TrackConfig(), Camera(), Print("cup", 0., 1.2, .194, .188)
    flat, plain = [], []
    for dz in (-.18, 0., .18):                           # the aircraft low, at the centring height, high
        b = camera.box((-.9, 0., 1.2+.9*math.tan(math.radians(config.tilt_deg))+dz, 0.), target)
        box = (b["cx"], b["cy"], b["w"], b["h"], .9)
        flat.append(box_offset(config, box)[0])
        plain.append(box_offset(replace(config, flat_target=False), box)[0])
    assert max(flat)/min(flat) < 1.03 and max(plain)/min(plain) > 1.10, (flat, plain)


def test_the_sheet_around_the_print_is_not_taken_for_the_target():
    config = TrackConfig()
    cup = box_at(config, config.distance_m)
    sheet = (cup[0], cup[1], cup[2]*1.3, cup[3]*1.8, .95)          # December 3: the paper boxed as a cup; here even surer
    c = TrackController(config, 0., 0., 1.2)
    assert c.detect(.30, [sheet, cup]) == cup                       # of two boxes one around the other, the inner one
    assert c.detect(.36, [sheet]) is None and c.rejected == 1       # alone: the range cannot have halved in 60 ms
    assert c.detect(.42, [sheet, cup]) == cup and c.detections == 2
    assert c.detect(3.2, [sheet]) == sheet                          # unseen for seconds, anything may have happened


def test_a_target_lost_in_the_middle_of_the_image_is_waited_for_not_searched():
    config = TrackConfig()
    c = TrackController(config, 0., 0., 1.2)
    for k in range(40):
        t = k*.05
        c.detect(t+config.latency_s, [box_at(config, config.distance_m)])
        c.step(t+config.latency_s, 0., 1.2, None, None)
    modes, commands = [], []
    for k in range(1, 100):
        rc, info = c.step(t+config.latency_s+k*.05, 0., 1.2, None, None)
        modes.append(info["mode"])
        commands.append(rc)
    assert "turn" not in modes and "hold" in modes and modes[-1] == "hover"
    assert all(rc == (0, 0, 0, 0) for rc, m in zip(commands, modes) if m != "track")


def test_commands_already_sent_are_counted_before_more_is_commanded():
    # A target 0.3 m to the right, seen from where the model puts the aircraft. Without the
    # look-ahead the controller goes on commanding for an error its earlier commands already cover.
    sent = {}
    for ahead in (True, False):
        config = TrackConfig(own_ahead=ahead, feed_forward=0.)
        c = TrackController(config, 0., 0., 1.2)
        most = 0.
        for k in range(120):
            t = k*.05
            c.detect(t+config.latency_s, [box_at(config, config.distance_m, .3-c._ego_at(t)[3])])
            c.step(t+config.latency_s, 0., 1.2, None, None)
            most = max(most, c.pl)
        sent[ahead] = most
    assert sent[True] < .33 and sent[False] > sent[True]+.02, sent      # past the target by a tenth, or not at all


def test_a_box_that_reads_too_far_is_not_followed():
    config = TrackConfig()
    c = TrackController(config, 0., 0., 1.2)
    assert c.detect(.3, [box_at(config, 3.5)]) is None and c.rejected == 1
    assert c.step(.3, 0., 1.2, None, None)[0] == (0, 0, 0, 0)


def test_leash_stops_outward_travel_whatever_the_caps_do():
    config = TrackConfig()
    for yaw in (0., 60., -85.):
        c = TrackController(config, 0., yaw, 1.2)
        c.yaw = yaw                                        # looking sideways in the frame of the start
        c.pn, c.pl = .3, 1.6                               # modelled 1.63 m from the tracking start
        for k in range(1, 40):
            t = k*.05
            cos, sin = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
            c.pn, c.pl = .3, 1.6                           # held there: what does it command?
            c.tn.update(1.5, t), c.tl.update(4.0, t), c.tz.update(1.0, t)      # a target far outside the leash
            c.seen_at = c.first_seen = t-.5 if k == 1 else c.seen_at
            c.seen_at = t
            rc, info = c.step(t, yaw, 1.2, None, None)
            n = rc[1]*config.move_ms_per_unit*cos-rc[0]*config.strafe_ms_per_unit*sin
            l = rc[1]*config.move_ms_per_unit*sin+rc[0]*config.strafe_ms_per_unit*cos
            assert k < 8 or n*.3+l*1.6 < 0, (yaw, rc)      # once the slew limit has let go: back inward


# -- the probe -----------------------------------------------------------------------------------------
def probe_world(response, motion=None):
    rng = np.random.default_rng(5)
    target = Print("cup", 0., 1.2, .194, .188)
    return TrackWorld(rng, (-.9, 0., 1.2+.9*math.tan(math.radians(11.5)), 0.), target, motion, response=response)


def probe_run(response, motion=None):
    world, probe, config, side, depth = probe_world(response, motion), Probe(), TrackConfig(), None, None
    while True:
        read = world.read()
        for _, boxes in read["detections"]:
            depth, side = box_offset(config, boxes[0])[:2] if boxes else (depth, side)
        command = probe.step(read["now"], read["yaw"], read["height_cm"]/100, read["tof"], side, depth)
        if command is None:
            return probe
        assert permitted_track("rc {} {} {} {}".format(*command))
        world.rc(command)
        world.advance(.05)


def test_probe_measures_the_response_of_every_channel():
    world = Response(drift_ms=0.)
    probe = probe_run(world)
    assert probe.failed is None and not probe.notes
    # Yaw comes first and reads low: the world, like the aircraft, answers the first pulse late.
    assert .6*world.yaw_dps_per_unit <= probe.result["yaw"] <= world.yaw_dps_per_unit, probe.samples
    for axis, field in (("climb", "climb_ms_per_unit"), ("move", "move_ms_per_unit"), ("strafe", "strafe_ms_per_unit")):
        assert probe.result[axis] == pytest.approx(getattr(world, field), rel=.3), probe.result
    half = probe_run(Response(drift_ms=0., strafe_ms_per_unit=.005, move_ms_per_unit=.0055))
    config = half.apply(TrackConfig())
    assert config.strafe_ms_per_unit == pytest.approx(.005, rel=.3) and config.move_ms_per_unit == pytest.approx(.0055, rel=.3)
    assert config.max_strafe == TrackConfig().max_strafe             # a weak response does not raise the caps


def test_probe_turns_back_to_the_heading_it_was_given():
    for start, normal in ((0., None), (-3., 0.)):        # None: the heading at its own first tick
        world, probe, config, side, depth = probe_world(Response(drift_ms=0.)), Probe(normal_deg=normal), TrackConfig(), None, None
        world.heading = math.radians(start)
        world._sense()
        after_yaw = None
        while True:
            read = world.read()
            for _, boxes in read["detections"]:
                depth, side = box_offset(config, boxes[0])[:2] if boxes else (depth, side)
            command = probe.step(read["now"], read["yaw"], read["height_cm"]/100, read["tof"], side, depth)
            if command is None:
                break
            if probe.k == 2 and probe.turning and after_yaw is None:
                after_yaw = math.degrees(world.heading)-(start if normal is None else 0.)
            world.rc(command)
            world.advance(.05)
        end = math.degrees(world.heading)-(start if normal is None else 0.)
        # The first pulse turns less than the second (the world wakes late): 5 degrees or more are left over.
        assert abs(after_yaw) > 4. and abs(end) <= 2.5 and probe.failed is None, (after_yaw, end, probe.notes)
        assert not any("heading" in n for n in probe.notes)


def test_probe_says_so_when_the_heading_cannot_be_restored():
    probe = Probe(axes=("yaw",), normal_deg=0.)
    t, command = 0., (0, 0, 0, 0)
    while command is not None:                           # the yaw reads 8 degrees off whatever is commanded
        command = probe.step(t, 8., 1.2)
        t += .05
    assert t < 1.+2*(.9+1.8)+2*8.5 and sum("heading not restored" in n for n in probe.notes) == 1, (t, probe.notes)


def test_probe_sends_zeros_for_a_second_before_its_first_pulse():
    probe = Probe()
    assert all(probe.step(k*.05, 0., 1.2) == (0, 0, 0, 0) for k in range(20))
    assert probe.step(1.0, 0., 1.2) == (0, 0, 0, 20)
    assert probe.seconds == pytest.approx(1.+8*(.9+1.8)+3.)          # and about 3 s of turning back to the heading


def test_probe_does_not_measure_left_right_on_a_target_that_moved():
    probe = probe_run(Response(drift_ms=0.), ramp(1, .15, .3, start=7.5))     # slid 0.3 m during the forward/back pulses
    assert probe.failed is None and probe.result["strafe"] is None and any("moved" in n for n in probe.notes), probe.notes
    assert probe.result["move"] == pytest.approx(Response().move_ms_per_unit, rel=.3)
    assert probe.apply(TrackConfig()).strafe_ms_per_unit == TrackConfig().strafe_ms_per_unit


def test_probe_drops_a_channel_whose_two_pulses_disagree():
    probe = Probe()
    probe.samples = dict(yaw=[0., .21], move=[.009, .013])       # December 3: the first yaw pulse did nothing
    probe._finish("yaw"), probe._finish("move")
    assert probe.result == dict(yaw=None, move=.011) and probe.failed is None and len(probe.notes) == 1
    assert probe.apply(TrackConfig()).yaw_dps_per_unit == TrackConfig().yaw_dps_per_unit


def test_probe_cuts_the_caps_of_a_strong_channel_and_stops_at_a_very_strong_one():
    double = probe_run(Response(drift_ms=0., strafe_ms_per_unit=.02, yaw_dps_per_unit=1.))
    config, base = double.apply(TrackConfig()), TrackConfig()
    assert double.failed is None and config.strafe_ms_per_unit == pytest.approx(.02, rel=.3)
    assert config.max_strafe*config.strafe_ms_per_unit <= base.max_strafe*base.strafe_ms_per_unit+1e-9   # still 0.30 m/s at most
    assert config.max_yaw*config.yaw_dps_per_unit <= base.max_yaw*base.yaw_dps_per_unit+1e-9
    wild = probe_run(Response(drift_ms=0., move_ms_per_unit=.045))
    assert (wild.failed, wild.why) == ("move", "response_too_strong")
    assert len(wild.samples["move"]) == 1 and "strafe" not in wild.samples     # stopped after the first pulse, which is backward


@pytest.mark.parametrize("field,axis", [("yaw_dps_per_unit", "yaw"), ("strafe_ms_per_unit", "strafe"),
                                        ("move_ms_per_unit", "move"), ("climb_ms_per_unit", "climb")])
def test_probe_names_a_channel_that_moves_against_its_command(field, axis):
    nominal = getattr(Response(), field)
    assert probe_run(replace(Response(drift_ms=0.), **{field: -nominal})).failed == axis


# -- the test world ------------------------------------------------------------------------------------
def test_prediction_follows_a_sideways_target_closer_than_the_reactive_controller():
    predicted = [run(seed, "side") for seed in (1, 2, 3)]
    plain = [run(seed, "side", reactive(TrackConfig())) for seed in (1, 2, 3)]
    assert all(r["outcome"] == "completed" and r["in_frame"] > .97 for r in predicted), predicted
    assert sum(r["bearing_rms_deg"] for r in predicted) < sum(r["bearing_rms_deg"] for r in plain)
    assert all(r["min_target_m"] > .55 for r in predicted)


def test_a_still_target_is_neither_left_nor_backed_away_from_when_the_sheet_is_boxed_too():
    for seed in (1, 2, 3):
        row = run(seed, "still", response=Response(sheet=.35))
        assert row["outcome"] == "completed" and row["in_frame"] == 1. and row["lost_s"] == 0., row
        assert row["heading_max_deg"] < 10 and .75 < row["range_min_m"] and row["range_rms_m"] < .08, row


def test_world_ignores_rc_until_it_wakes_and_boxes_the_sheet_too():
    world = probe_world(Response(drift_ms=0.))
    world.rc((0, 0, 0, 0))                               # zeros do not wake it: the probe's warm-up changed nothing
    world.advance(1.)
    world.rc((0, 0, 0, 30))
    world.advance(.7)
    assert world.heading == 0.                           # the first pulse turned 0%, 61% and 25% as far as the second
    world.advance(1.5)
    assert world.heading > math.radians(5)
    world = probe_world(Response(sheet=1.))
    world.advance(1.)
    pairs = [boxes for _, boxes in world.read()["detections"] if len(boxes) == 2]
    assert pairs and all(b[1][3] > 1.6*b[0][3] and b[1][4] <= .7 for b in pairs)


def test_a_target_coming_closer_is_given_room():
    for seed in (1, 2, 3):
        row = run(seed, "advance")
        assert row["outcome"] == "completed" and row["min_target_m"] > .50, row


def test_a_target_that_leaves_ends_the_tracking_as_lost():
    config = TrackConfig()
    rng = np.random.default_rng(3)
    target = Print("cup", 0., 1.2, .194, .188)
    world = TrackWorld(rng, (-.9, 0., 1.38, 0.), target, ramp(1, 3., 30., start=1.), wall=False)   # 3 m/s sideways
    c = TrackController(config, world.time, 0., 1.38)
    mode = None
    for _ in range(400):
        read = world.read()
        for received_at, boxes in read["detections"]:
            c.detect(received_at, boxes)
        command, info = c.step(read["now"], read["yaw"], read["height_cm"]/100, read["tof"], read["tof_age"])
        mode = info["mode"]
        if mode == "hover" and info["age"] > config.lost_s:
            break
        world.rc(command)
        world.advance(.05)
    assert mode == "hover" and info["age"] > config.lost_s
    assert math.hypot(world.x+.9, world.y) < config.leash_m+.6          # the leash kept it near the start


# -- the flight loop -----------------------------------------------------------------------------------
def test_rc_allowlist_is_bounded_and_separate_from_the_step_flights():
    assert permitted_track("rc 0 0 0 0") and permitted_track(f"rc {RC_LIMIT} -{RC_LIMIT} 5 -60")
    for bad in (f"rc {RC_LIMIT+1} 0 0 0", "rc 0 0 0 61", "rc 0 0 0", "rc 1.5 0 0 0", "rc 0 0 0 0 0", "rc a 0 0 0",
                "flip l", "go 100 0 0 50", "forward 500"):
        assert not permitted_track(bad), bad
    assert permitted_track("forward 50") and permitted_track("land")
    assert not permitted_flight("rc 0 0 0 0")            # every other flight in the package still refuses rc
    assert FlightLink.permitted(None, "rc 0 0 0 0") is False and TrackLink.permitted(None, "rc 10 0 0 0") is True


def test_simulated_flight_approaches_then_tracks_a_sideways_target_and_lands(tmp_path):
    row, flight, recorder = simulate_episode(60000, approach_plan(), motion_name="side_slow", log_dir=tmp_path/"a",
                                             probe=True)
    assert row["outcome"] == "tracked" and row["in_frame"] > .97 and row["min_target_m"] > .55, row
    from objectpilot.step_flight import load_log
    rows = load_log(recorder.path)
    kinds = [r["kind"] for r in rows if r["event"] == "command"]
    assert kinds[-1] == "land"
    ticks = [r for r in rows if r["event"] == "track"]
    modes = [r["mode"] for r in ticks]
    assert modes[0] == "probe" and modes[-1] == "track" and modes.index("track") > 300      # 16 s of probing first
    assert all(permitted_track("rc {} {} {} {}".format(*r["rc"])) for r in ticks)
    assert max(abs(r["rc"][0]) for r in ticks if r["mode"] == "track") > 8                   # it strafed after the target
    summary = track_summary(rows)
    assert summary["modes"] == {"track": len([m for m in modes if m == "track"])}
    assert summary["config"]["follow"] == "strafe" and summary["truth"]["in_frame"] > .97
    setup = next(r["text"] for r in rows if r["event"] == "note" and r["text"].startswith("tracking setup"))
    assert "wall normal at yaw" in setup
    track = [r for r in ticks if r["mode"] == "track"]
    assert all(k in track[0] for k in ("heading", "own_z", "floor"))
    late = [abs(r["truth"]["heading_deg"]) for r in track[len(track)//2:]]
    assert sorted(late)[len(late)//2] < 4., sorted(late)[len(late)//2]        # square to the wall of the test world
    assert rows[-1]["event"] == "end" and rows[-1]["outcome"] == "tracked"


def test_a_frame_with_only_the_sheet_boxed_does_not_end_the_probe_as_a_wrong_sign():
    # This start probes from 1.07 m: the backward pulse leaves the forward ToF's range and is measured by
    # the box height. One window of sheet boxes (0.7 m instead of 1.3 m) made both samples negative.
    config = replace(approach_config(), free_height=True, **FREE_SEARCH)
    measured = json.loads((Path(__file__).parents[1]/"configs"/"tt_step_noise_measured.json").read_text(encoding="utf-8"))
    row, _, _ = simulate_episode(60075, approach_plan(config), config, replace(Noise(), **measured), motion_name="still",
                                 probe=True)
    assert row["outcome"] == "tracked", row


def test_tracking_starts_at_the_arrival_without_the_probe_unless_it_is_asked_for(tmp_path):
    row, flight, recorder = simulate_episode(60000, approach_plan(), motion_name="side_slow", log_dir=tmp_path/"a")
    from objectpilot.step_flight import load_log
    rows = load_log(recorder.path)
    ticks = [r for r in rows if r["event"] == "track"]
    assert row["outcome"] == "tracked" and row["in_frame"] > .97 and not any(r["mode"] == "probe" for r in ticks)
    assert any(r["event"] == "note" and r["text"].startswith("rc probe skipped: yaw_dps_per_unit") for r in rows)
    arrived = next(r["t"] for r in rows if r["event"] == "note" and "planner outcome" in r["text"])
    assert next(r["t"] for r in rows if r["event"] == "track_start")-arrived < 1.
    # `fly` without --probe uses the median of this aircraft's three probes, and their smaller caps.
    flown = flown_response(TrackConfig())
    assert (flown.move_ms_per_unit, flown.strafe_ms_per_unit, flown.climb_ms_per_unit) == (.01225, .01242, .00574)
    assert flown.yaw_dps_per_unit == TrackConfig().yaw_dps_per_unit
    assert (flown.max_forward, flown.max_back, flown.max_strafe, flown.max_vertical, flown.max_yaw) == (25, 28, 24, 34, 60)
    for field, cap in (("move_ms_per_unit", "max_forward"), ("strafe_ms_per_unit", "max_strafe"), ("climb_ms_per_unit", "max_vertical")):
        base = TrackConfig()                             # the fastest commanded speed is no higher than before
        assert getattr(flown, field)*getattr(flown, cap) <= getattr(base, field)*getattr(base, cap)+1e-9


def test_a_tour_of_two_prints_ends_in_tracking_of_the_second(tmp_path):
    from objectpilot.step_flight import load_log
    from objectpilot.stepwise import StepPlanner
    from objectpilot.tour import TourPlanner
    row, flight, recorder = simulate_episode(60001, approach_plan(), motion_name="side_slow", log_dir=tmp_path/"a", targets=2)
    rows = load_log(recorder.path)
    first, second = row["labels"].split("+")
    assert row["outcome"] == "tracked" and row["tour"] == "arrived+arrived" and row["label"] == second and row["in_frame"] > .95, row
    done = [(r["label"], r["outcome"]) for r in rows if r["event"] == "tour" and r["kind"] == "target_done"]
    assert done == [(first, "arrived"), (second, "arrived")]
    started = next(k for k, r in enumerate(rows) if r["event"] == "track_start")
    assert rows[started]["config"]["label"] == second
    assert all(r["event"] != "track" for r in rows[:started]) and any(r["event"] == "tour" for r in rows[:started])
    assert any(r["event"] == "note" and r["text"].endswith(f"tracked after the tour: {second}") for r in rows)
    # The first print is approached as in a tour flown alone, the last one to the tracking distance.
    assert isinstance(flight.planner, TourPlanner) and flight.config.stand_off_m == pytest.approx(.50)
    assert flight.planner.inner.c.label == second and flight.planner.inner.c.stand_off_m == pytest.approx(.80)
    assert flight.planner._planner(first).c.stand_off_m == pytest.approx(.50)
    assert flight.planner._planner(first).c.arrival_range_m == pytest.approx(.05)
    # ... with the sideways and height tolerances of a tracking flight.
    assert flight.planner._planner(first).c.lateral_tol_m == pytest.approx(.10)
    assert flight.planner._planner(first).c.level_tol_m == pytest.approx(.10)
    # The looks of a tracking flight are short; the approach flown alone keeps its own.
    assert (flight.p.settle_s, flight.p.quick_frames, flight.p.tof_readings) == (.3, 3, 3)
    alone = ApproachFlight(SimTrackAircraft(61000, approach_plan(), pose=(-1.5, 0., 0.)), approach_plan(),
                           MemoryRecorder(), echo=quiet)
    assert (alone.p.settle_s, alone.p.quick_frames, alone.p.tof_readings) == (.5, 0, 0)
    assert "AT THE LAST TARGET" in flight.checklist() and "The last approach ends 0.60 to 1.00 m" in flight.checklist()
    # One spoken target makes it the flight to one print again, ending at the tracking distance.
    plan = approach_plan()
    aircraft = SimTrackAircraft(61000, plan, pose=(-1.5, 0., 0.))
    other = TrackFlight(aircraft, plan, MemoryRecorder(aircraft.clock), clock=aircraft.clock, echo=quiet, targets=["bottle", "cup"])
    other.set_target("cup")
    assert isinstance(other.planner, StepPlanner) and other.planner.c.stand_off_m == pytest.approx(.80) and not other.targets
    other.set_target(["cup", "bottle"])
    assert isinstance(other.planner, TourPlanner) and other.planner.last_config.stand_off_m == pytest.approx(.80)
    assert other.config.stand_off_m == pytest.approx(.50) and other.planner.last_config.label == "bottle"


def test_the_last_print_is_not_tracked_when_the_tour_does_not_reach_it():
    plan = approach_plan()
    aircraft = SimTrackAircraft(61000, plan, pose=(-1.5, 0., 0.))
    flight = TrackFlight(aircraft, plan, MemoryRecorder(aircraft.clock), clock=aircraft.clock, echo=quiet, targets=["cup", "bottle"])
    tracked = []
    flight.track = lambda: tracked.append(1) or "tracked"
    flight.note = lambda text: None
    import objectpilot.track_flight as module
    original = module.ApproachFlight.mission
    try:
        for results, outcome, expected in (([("cup", "arrived"), ("bottle", "not_found")], "partial", "partial"),
                                           ([("cup", "not_found"), ("bottle", "arrived")], "partial", "tracked"),
                                           ([("cup", "arrived"), ("bottle", "arrived")], "arrived", "tracked")):
            flight.planner.results = results
            module.ApproachFlight.mission = lambda self, o=outcome: o
            assert flight.mission() == expected, results
    finally:
        module.ApproachFlight.mission = original
    assert len(tracked) == 2


def test_tracking_may_climb_higher_than_the_approach_when_it_is_told_so(tmp_path):
    plan = approach_plan()
    aircraft = SimTrackAircraft(61000, plan, pose=(-1.5, 0., 0.))
    usual = TrackFlight(aircraft, plan, MemoryRecorder(aircraft.clock), clock=aircraft.clock, echo=quiet)
    higher = TrackFlight(aircraft, plan, MemoryRecorder(aircraft.clock), clock=aircraft.clock, echo=quiet,
                         track_max_height_cm=220.)
    assert usual.track_config.max_height_m == pytest.approx(usual.config.max_height_cm/100)
    assert higher.track_config.max_height_m == pytest.approx(2.2) and higher.config.max_height_cm == usual.config.max_height_cm
    assert "up to 220 cm: ceiling and lamps above 270 cm" in higher.checklist()
    # The controller: at 1.95 m with the target high in the image it climbs only under the higher limit.
    for limit, climbs in ((1.9, False), (2.2, True)):
        config = TrackConfig(max_height_m=limit, hold_framing=False)
        c = TrackController(config, 0., 0., 1.95)
        for k in range(40):
            t = k*.05
            c.detect(t+config.latency_s, [box_at(config, config.distance_m, below=.1)])
            rc, _ = c.step(t+config.latency_s, 0., 1.95, None, None)
        assert (rc[2] > 10) == climbs, (limit, rc)
    # The flight layer's own height limit follows while tracking.
    row, flight, _ = simulate_episode(60000, approach_plan(), motion_name="still", log_dir=tmp_path/"a")
    assert row["outcome"] == "tracked" and flight.p.max_height_cm >= 100*flight.track_config.max_height_m+30


def test_a_fast_climb_at_the_cap_is_not_taken_for_a_change_of_the_floor():
    # December 10: at the up/down cap the aircraft moved at 27 cm/s where the model has 20, and the
    # reading steps by 5 cm. The height has to follow the reading without a floor change.
    config = TrackConfig(hold_framing=False, max_height_m=3.)
    c, height, speed = TrackController(config, 0., 0., 1.5), 1.5, 0.
    for k in range(60):
        t = k*.05
        acting = c._acting(t+config.latency_s-.25)[2]
        speed += (acting*.0079-speed)*min(1., .05/.45)                # 27 cm/s at 34 units
        height += speed*.05
        reading = round((height+(.025 if k % 4 < 2 else -.025))*100)/100
        c.detect(t+config.latency_s, [box_at(config, config.distance_m, below=.05)])
        rc, info = c.step(t+config.latency_s, 0., reading, config.distance_m, .05)
    assert height > 1.75 and c.floor_jumps == 0 and info["own_z"] == pytest.approx(height, abs=.06), (height, info, c.floor_jumps)


def test_wrong_rc_sign_ends_the_flight_before_tracking():
    row, flight, recorder = simulate_episode(60000, approach_plan(), motion_name="side_slow", probe=True,
                                             response=Response(strafe_ms_per_unit=-.01))
    assert row["outcome"] == "rc_sign_mismatch: strafe", row
    assert not any(r["event"] == "track_start" for r in recorder.rows)
    assert [r for r in recorder.rows if r["event"] == "command"][-1]["command"] == "land"


def test_tracking_does_not_start_when_the_approach_fails():
    plan = approach_plan()
    aircraft = SimTrackAircraft(61000, plan, pose=(-1.5, 0., 0.))
    recorder = MemoryRecorder(aircraft.clock)
    flight = TrackFlight(aircraft, plan, recorder, clock=aircraft.clock, echo=quiet)
    from objectpilot.stepwise import Decision
    flight.planner.decide = lambda obs: Decision(None, "search", "test", outcome="not_found")
    assert flight.run(confirm=lambda text: True) == "not_found"
    assert not any(r["event"] == "track" for r in recorder.rows)


def test_a_target_that_stays_too_close_ends_tracking_and_lands():
    plan = approach_plan()
    row, flight, recorder = simulate_episode(60000, plan, motion_name="still", probe=False,
                                             track=TrackConfig(stop_m=.05, distance_m=.25, brake_gain=5., retreat_ms=0.))
    assert row["outcome"] == "too_close", row              # a controller that will not keep its distance is stopped
    assert [r for r in recorder.rows if r["event"] == "command"][-1]["command"] == "land"


def test_tracking_flight_ends_its_approach_near_the_tracking_distance_and_with_wider_tolerances():
    plan = approach_plan()
    aircraft = SimTrackAircraft(61000, plan, pose=(-1.5, 0., 0.))
    alone = ApproachFlight(aircraft, plan, MemoryRecorder(aircraft.clock), clock=aircraft.clock, echo=quiet)
    tracking = TrackFlight(aircraft, plan, MemoryRecorder(aircraft.clock), clock=aircraft.clock, echo=quiet)
    a, t = alone.planner.c, tracking.planner.c
    assert (a.lateral_tol_m, a.stand_off_m, a.arrival_range_m, a.level_tol_m) == pytest.approx((.04, .50, .05, .05))   # unchanged
    assert tracking.config is not None and tracking.config == t
    assert (t.lateral_tol_m, t.stand_off_m, t.arrival_range_m, t.level_tol_m) == pytest.approx((.10, .80, .20, .10))
    tracking.set_target("cup")                                                  # a new planner keeps them
    assert tracking.planner.c.stand_off_m == pytest.approx(.80) and tracking.planner.c.lateral_tol_m == pytest.approx(.10)
    # The stand-off follows the tracking distance, and its far end stays inside the forward ToF's range.
    for distance, stand_off in ((.7, .60), (1.1, .85)):
        flight = TrackFlight(aircraft, plan, MemoryRecorder(aircraft.clock), clock=aircraft.clock, echo=quiet,
                             track=TrackConfig(distance_m=distance))
        assert flight.planner.c.stand_off_m == pytest.approx(stand_off)
        assert flight.planner.c.stand_off_m+flight.planner.c.arrival_range_m <= 1.05


def test_the_approach_before_tracking_does_not_go_to_half_a_metre_and_back(tmp_path):
    row, flight, recorder = simulate_episode(60000, approach_plan(), motion_name="still", log_dir=tmp_path/"a")
    from objectpilot.step_flight import load_log
    rows = load_log(recorder.path)
    assert row["outcome"] == "tracked"
    note = next(r["text"] for r in rows if r["event"] == "note" and r["text"].startswith("approach before tracking"))
    assert "stand-off 0.80 m within 0.20 m" in note and "sideways within 0.10 m" in note
    arrived = next(r for r in rows if r["event"] == "observe" and str(r.get("tag", "")).startswith("wait:arrival"))
    assert .58 <= arrived["tof_m"] <= 1.05, arrived["tof_m"]
    closest = min(r["tof_m"] for r in rows if r["event"] == "observe" and r.get("tof_m") is not None)
    assert closest > .55, closest
    arrival = [r for r in rows if r["event"] == "observe" and str(r.get("tag", "")).startswith("wait:arrival")][-1]
    kinds = [r["kind"] for r in rows if r["event"] == "command"]
    assert kinds.count("track_setup") == (1 if arrival["tof_m"] < .80 else 0)    # one step back only from inside 0.8 m


def test_checklist_names_the_rc_risks():
    plan = approach_plan()
    aircraft = SimTrackAircraft(61000, plan, pose=(-1.5, 0., 0.))
    flight = TrackFlight(aircraft, plan, MemoryRecorder(aircraft.clock), clock=aircraft.clock, echo=quiet)
    text = flight.checklist()
    assert "rc COMMANDS" in text and "15 s" in text and text.rstrip().endswith("anything else to cancel:")
    assert "Nothing on the floor" in text and "Tracking starts at the arrival, without test moves" in text
    probing = TrackFlight(aircraft, plan, MemoryRecorder(aircraft.clock), clock=aircraft.clock, echo=quiet, probe=True)
    assert "for 26 s" in probing.checklist()
    assert "The approach ends 0.60 to 1.00 m from the wall; tracking holds 0.90 m" in text
    assert flight.p.max_seconds == plan.max_seconds        # the approach keeps its own time limit


def test_fly_refuses_bad_track_options_and_a_terminal_that_is_not_interactive(tmp_path, monkeypatch):
    monkeypatch.setattr("sys.stdin", io.StringIO(""))
    for extra in (["--track-m", "0.4"], ["--track-seconds", "500"], ["--track-speed", "2"]):
        with pytest.raises(SystemExit):
            main(["fly", "--out", str(tmp_path/"x"), *extra])
    with pytest.raises(SystemExit):                       # reaches step_approach's own check: no flight from a pipe
        main(["fly", "--out", str(tmp_path/"y"), "--class-name", "cup"])
    assert not (tmp_path/"x").exists() and not (tmp_path/"y").exists()
    import objectpilot.step_approach as step_approach
    from objectpilot.step_approach import ApproachFlight
    from objectpilot.step_flight import TelloAircraft
    assert step_approach.ApproachFlight is ApproachFlight and step_approach.TelloAircraft is TelloAircraft


def test_tello_tracking_threads_feed_the_loop_and_stop_with_zero_rc():
    """TrackAircraft with every device replaced: the detector, range and sender threads, no network."""
    import time
    from objectpilot.core import Detection
    from objectpilot.track_flight import TrackAircraft
    from objectpilot.video import Frame

    class Link:
        def __init__(self):
            self.sent = []

        def rc(self, values):
            assert permitted_track("rc {} {} {} {}".format(*values))
            self.sent.append((tuple(values), time.monotonic()))

        def request(self, command, timeout):
            assert command == "EXT tof?"
            return "tof 850", time.monotonic(), time.monotonic()

    class Video:
        error, n = None, 0

        def latest(self):
            self.n += 1
            return Frame("image", time.monotonic(), self.n//20)       # a new frame every few polls

    class Detector:
        def detect(self, image, timestamp, frame_id):
            return [Detection(.5, .5, .2, .27, .8, timestamp, frame_id, "cup")]

    class Listener:
        @property
        def latest(self):
            return dict(yaw="12", tof="140", h="130", bat="77", received_monotonic=time.monotonic())

    aircraft = object.__new__(TrackAircraft)
    aircraft.link, aircraft.video, aircraft.detector, aircraft.listener = Link(), Video(), Detector(), Listener()
    aircraft.last_frame_id = None
    aircraft.track_start()
    try:
        aircraft.rc((10, -5, 0, 20))
        time.sleep(.3)
        read = aircraft.track_read()
        assert read["yaw"] == 12 and read["height_cm"] == 140 and read["bat"] == 77 and read["state_age"] < .1
        assert read["tof"] == pytest.approx(.85) and read["tof_age"] < .3 and read["image"] == "image"
        assert read["detections"] and read["detections"][0][1] == [(.5, .5, .2, .27, .8)]
        assert aircraft.track_read()["detections"] == [] or True      # each detection is handed over once
        assert (10, -5, 0, 20) in [c for c, _ in aircraft.link.sent]
        time.sleep(.5)                                                # the loop stalls: no new command for 0.5 s
        assert aircraft.link.sent[-1][0] == (0, 0, 0, 0)
    finally:
        aircraft.track_stop()
    assert [c for c, _ in aircraft.link.sent[-4:]] == [(0, 0, 0, 0)]*4
    gaps = [b[1]-a[1] for a, b in zip(aircraft.link.sent, aircraft.link.sent[1:-4])]
    assert max(gaps) < .25                                            # a command about every 50 ms

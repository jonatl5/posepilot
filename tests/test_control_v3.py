"""Control-v3 behavior: hold bridging, lock coasting, clearance hysteresis and the stand-off cap.

research/CONTROL_V3_PROPOSAL.md measures every change against control-v2; these tests fix
the fail-closed properties those measurements rely on and the contract bump itself.
"""
import csv
import json
import subprocess
import sys
from dataclasses import asdict
from pathlib import Path

import numpy as np
import pytest

from objectpilot.core import (CONTROL_CONTRACT, CONTROL_V2_BEHAVIOR, CONTROL_V3, Config, ControlBehavior, Detection,
                              FeatureBuilder, RangeSample, Supervisor, policy_contract)
from objectpilot.env import ApproachEnv
from objectpilot.evaluate import FullForwardProbe, benchmark, load_policy
from objectpilot.pipeline import ApproachPipeline
from objectpilot.vision import TargetLock

ROOT = Path(__file__).resolve().parents[1]
CONFIG = Config.from_json(ROOT/'configs/wall_approach.json')


def det(t, frame, distance=.65, cx=.5):
    return Detection(cx, .5, .3, .22/distance, .9, t, frame)


def ranged(t, distance=.65):
    return RangeSample(distance, t, 'forward_custom')


def window_tick(i, distance=.65, cx=.5):
    """Detection and range for tick i at 10 Hz; the defaults sit inside the arrival window."""
    return det(i*.1, i, distance, cx), ranged(i*.1, distance)


def run(pipeline, ticks, flags=None):
    flags = flags or {}
    return [pipeline.step(d, r, i*.1, **flags.get(i, {})) for i, (d, r) in enumerate(ticks)]


def obs_at(builder, distance, t, cx=.5):
    return builder.build(det(t, int(round(t*10)), distance, cx), ranged(t, distance), t, [0, 0])


def test_contract_is_control_v3_and_committed_v2_checkpoints_are_rejected(tmp_path):
    assert CONTROL_CONTRACT == 'objectpilot-control-v3'
    contract = policy_contract(Config())
    assert contract['control_contract'] == 'objectpilot-control-v3' and contract['schema'] == 'objectpilot-v1-16x4'
    records = sorted((ROOT/'docs/evidence/control-v2/tuning').glob('ppo-*-metadata.json'))
    assert len(records) == 6
    for record in records:
        metadata = json.loads(record.read_text(encoding='utf-8'))
        # Same layout and configuration as today: only the behavior version keeps these checkpoints out.
        assert metadata['control_contract'] == 'objectpilot-control-v2'
        assert metadata['schema'] == contract['schema'] and metadata['config'] == asdict(CONFIG)
        folder = tmp_path/record.stem
        folder.mkdir()
        (folder/'metadata.json').write_text(json.dumps(metadata), encoding='utf-8')
        with pytest.raises(ValueError, match='control_contract'):
            load_policy(folder/'policy.zip', CONFIG)


@pytest.mark.parametrize('values', [dict(lock_coast_frames=-1), dict(lock_coast_frames=1.5), dict(clearance_release_m=-.1),
                                    dict(clearance_release_m=float('nan')), dict(hold_bridges_gaps=1)])
def test_behavior_switches_are_validated(values):
    with pytest.raises(ValueError):
        ControlBehavior(**values)
    assert CONTROL_V3.ablations() == [] and set(CONTROL_V2_BEHAVIOR.ablations()) == set(asdict(CONTROL_V3))


@pytest.mark.parametrize('missing', [('detection',), ('range',), ('detection', 'range')])
def test_hold_survives_a_short_measurement_gap_with_zero_command(missing):
    p = ApproachPipeline(CONFIG)
    ticks = [window_tick(i) for i in range(21)]
    d, r = ticks[10]
    ticks[10] = (None if 'detection' in missing else d, None if 'range' in missing else r)
    rows = run(p, ticks)
    assert all(row['rc'] == (0, 0, 0, 0) for row in rows)
    assert rows[10]['supervisor'] in ('stale_or_missing_detection', 'near_range_unavailable') and not rows[10]['arrived']
    assert not rows[19]['arrived'] and rows[20]['arrived'] and rows[20]['supervisor'] == 'arrived'
    assert (p.arrival.bridged, p.arrival.resets) == (1, 0)


@pytest.mark.parametrize('length,survives', [(1, True), (3, True), (4, False)])
def test_hold_bridges_only_gaps_shorter_than_frame_stale(length, survives):
    p = ApproachPipeline(CONFIG)
    ticks = [window_tick(i) for i in range(25)]
    for i in range(10, 10+length):
        ticks[i] = (None, ticks[i][1])
    rows = run(p, ticks)
    assert rows[20]['arrived'] == survives
    assert (p.arrival.bridged, p.arrival.resets) == ((length, 0) if survives else (3, 1))


def test_arrival_never_latches_on_a_gap_tick():
    p = ApproachPipeline(CONFIG)
    ticks = [window_tick(i) for i in range(22)]
    ticks[20] = (None, ticks[20][1])
    rows = run(p, ticks)
    assert not rows[20]['arrived'] and rows[20]['supervisor'] == 'stale_or_missing_detection'
    assert rows[21]['arrived']


@pytest.mark.parametrize('tick,flags', [
    (window_tick(10, cx=.8), {}),         # both measurements present, target off center
    (window_tick(10, distance=.9), {}),   # tracking outside the arrival window
    (window_tick(10, distance=.3), {}),   # front clearance stop
    (window_tick(10), {'operator_stop': True}),
])
def test_measured_violations_and_stops_still_reset_the_hold(tick, flags):
    p = ApproachPipeline(CONFIG)
    ticks = [window_tick(i) for i in range(21)]
    ticks[10] = tick
    rows = run(p, ticks, {10: flags})
    assert not rows[20]['arrived'] and (p.arrival.bridged, p.arrival.resets) == (0, 1)


def test_control_v2_behavior_resets_the_hold_on_any_gap():
    p = ApproachPipeline(CONFIG, behavior=CONTROL_V2_BEHAVIOR)
    ticks = [window_tick(i) for i in range(21)]
    ticks[10] = (None, ticks[10][1])
    rows = run(p, ticks)
    assert not rows[20]['arrived'] and (p.arrival.bridged, p.arrival.resets) == (0, 1)


def test_target_lock_coasts_a_confirmed_target_through_a_short_gap():
    lock = TargetLock()
    assert lock.coast_frames == CONTROL_V3.lock_coast_frames == 1
    assert [lock.select([det(f*.1, f)], f) is not None for f in range(3)] == [False, False, True]
    assert lock.select([], 3) is None                    # empty frame: no detection, zero command this tick
    assert lock.select([det(.4, 4)], 4) is not None      # the confirmed target resumes without a new confirmation
    assert lock.select([], 5) is None and lock.select([], 6) is None
    assert lock.select([det(.7, 7)], 7) is None          # two empty frames exceed the coast: confirm again
    assert lock.select([det(.8, 8)], 8) is None and lock.select([det(.9, 9)], 9) is not None
    assert lock.select([], 10) is None
    other = Detection(.1, .1, .1, .1, .9, 1.1, 11)
    assert lock.select([other], 11) is None              # a different object after the gap inherits nothing


def test_unconfirmed_targets_never_coast_and_the_coast_length_is_configurable():
    lock = TargetLock(coast_frames=2)
    assert lock.select([det(0, 0)], 0) is None and lock.select([det(.1, 1)], 1) is None
    assert lock.select([], 2) is None
    assert lock.select([det(.3, 3)], 3) is None          # confirmation restarts after a gap
    assert lock.select([det(.4, 4)], 4) is None and lock.select([det(.5, 5)], 5) is not None
    assert lock.select([], 6) is None and lock.select([], 7) is None
    assert lock.select([det(.8, 8)], 8) is not None      # two empty frames coast with coast_frames=2
    for frame in (9, 10, 11):
        assert lock.select([], frame) is None
    assert lock.select([det(1.2, 12)], 12) is None       # three empty frames lose the target
    v2 = TargetLock(coast_frames=0)
    for frame in range(3):
        v2.select([det(frame*.1, frame)], frame)
    assert v2.select([], 3) is None and v2.select([det(.4, 4)], 4) is None


def test_front_clearance_stop_latches_until_the_release_margin():
    b, s = FeatureBuilder(CONFIG), Supervisor(CONFIG)
    readings = [(.60, 'tracking'), (.39, 'front_clearance_stop'), (.42, 'front_clearance_stop'),
                (.449, 'front_clearance_stop'), (.46, 'tracking'), (.405, 'tracking'), (.395, 'front_clearance_stop')]
    for i, (distance, expected) in enumerate(readings):
        command, reason = s.apply([1, 0], obs_at(b, distance, i*.1))
        assert reason == expected, (distance, reason)
        assert expected == 'tracking' or np.all(command == 0)
    # A missing range keeps the latched stop; only a valid range above the margin releases it.
    command, reason = s.apply([1, 0], b.build(det(.7, 7, .4), None, .7, [0, 0]))
    assert reason == 'front_clearance_stop' and np.all(command == 0)
    assert s.apply([1, 0], obs_at(b, .42, .8))[1] == 'front_clearance_stop'
    assert s.apply([1, 0], obs_at(b, .50, .9))[1] == 'tracking'


def test_range_noise_cannot_toggle_a_latched_stop():
    b, s = FeatureBuilder(CONFIG), Supervisor(CONFIG)
    assert s.apply([1, 0], obs_at(b, .395, 0.))[1] == 'front_clearance_stop'
    for i, distance in enumerate([.405, .395, .41, .395, .405]*2, 1):
        command, reason = s.apply([1, 0], obs_at(b, distance, i*.1))
        assert reason == 'front_clearance_stop' and np.all(command == 0)
    b2, v2 = FeatureBuilder(CONFIG), Supervisor(CONFIG, CONTROL_V2_BEHAVIOR)
    assert v2.apply([1, 0], obs_at(b2, .395, 0.))[1] == 'front_clearance_stop'
    assert v2.apply([1, 0], obs_at(b2, .405, .1))[1] == 'tracking'  # control-v2: noise re-enables tracking


def test_no_forward_below_the_stand_off_and_never_reverse():
    b, s = FeatureBuilder(CONFIG), Supervisor(CONFIG)
    command, reason = s.apply([1, .5], obs_at(b, .60, 0.))
    assert reason == 'tracking' and command[0] == 0 and command[1] > 0   # turning stays available
    command, reason = s.apply([1, 0], obs_at(b, .70, .1))
    assert reason == 'tracking' and command[0] > 0                        # above the stand-off the braking ramp applies
    assert s.apply([-1, 0], obs_at(b, .70, .2))[0][0] == 0                # reverse is never authorized
    uncapped = Supervisor(CONFIG, ControlBehavior(stand_off_forward_cap=False))
    assert uncapped.apply([1, 0], obs_at(FeatureBuilder(CONFIG), .60, 0.))[0][0] > 0


def test_full_forward_probe_creeps_under_v2_and_is_held_at_the_stand_off_under_v3():
    probe = FullForwardProbe(CONFIG)
    assert probe.predict(obs_at(FeatureBuilder(CONFIG), 1., 0.))[0] == 1.
    v2 = benchmark(1, 20007, config=CONFIG, behavior=CONTROL_V2_BEHAVIOR, probe='full-forward')[0]
    v3 = benchmark(1, 20007, config=CONFIG, probe='full-forward')[0]
    assert v2['outcome'] == 'minimum_distance' and v2['minimum_clearance_m'] <= CONFIG.minimum_m
    assert v3['outcome'] != 'minimum_distance' and v3['minimum_clearance_m'] > .5


def test_simulator_and_pipeline_share_the_behavior():
    env = ApproachEnv(CONFIG, randomized=False, behavior=CONTROL_V2_BEHAVIOR)
    obs, _ = env.reset(seed=42)
    camera = ApproachPipeline(CONFIG, behavior=CONTROL_V2_BEHAVIOR)
    for _ in range(CONFIG.max_steps):
        row = camera.step(env.detection, env.range_sample, env.time)
        obs, _, term, trunc, info = env.step(row['proposed_action'])
        assert row['safe_action'] == info['safe_action'] and row['supervisor'] == info['supervisor']
        if term or trunc:
            break
    assert info['success'] and {'hold_resets', 'hold_gaps_bridged'} <= set(info)
    assert env.b == camera.b == env.gate.b == env.gate.supervisor.b == env.gate.arrival.b == CONTROL_V2_BEHAVIOR
    assert env.target_lock.coast_frames == 0
    default = ApproachEnv(CONFIG)
    default.reset(seed=1)
    assert default.b == CONTROL_V3 and default.target_lock.coast_frames == 1


def test_control_v2_ablation_reproduces_the_published_control_v2_episodes():
    published = list(csv.DictReader((ROOT/'docs/evidence/control-v2/pid-episodes.csv').open(encoding='utf-8')))
    rows = benchmark(len(published), int(published[0]['seed']), config=CONFIG, behavior=CONTROL_V2_BEHAVIOR)
    assert len(published) == 30 and sum(r['success'] for r in rows) == 25
    for row, record in zip(rows, published):
        assert (row['seed'], row['outcome']) == (int(record['seed']), record['outcome'])
        assert row['time_s'] == pytest.approx(float(record['time_s']), abs=1e-9)
        assert row['final_clearance_m'] == pytest.approx(float(record['final_clearance_m']), abs=1e-9)


def test_evaluate_records_ablations_and_refuses_them_with_a_checkpoint(tmp_path):
    def evaluate(*args):
        return subprocess.run([sys.executable, '-m', 'objectpilot.evaluate', '--config', str(ROOT/'configs/wall_approach.json'),
                               '--episodes', '1', '--seed', '20000', *map(str, args)], capture_output=True, text=True)

    assert evaluate('--out', tmp_path/'v3').returncode == 0
    v3 = json.loads((tmp_path/'v3/summary.json').read_text(encoding='utf-8'))
    assert v3['behavior'] == asdict(CONTROL_V3) and v3['behavior_label'] == 'control-v3' and 'measurement_note' not in v3
    assert v3['control_contract'] == 'objectpilot-control-v3' and v3['probe'] is None
    assert {'outcomes', 'minimum_clearance_m', 'hold_resets_per_episode', 'hold_gaps_bridged_per_episode'} <= set(v3)
    assert evaluate('--control-v2', '--out', tmp_path/'v2').returncode == 0
    v2 = json.loads((tmp_path/'v2/summary.json').read_text(encoding='utf-8'))
    assert v2['behavior'] == asdict(CONTROL_V2_BEHAVIOR) and 'control-v2' in v2['behavior_label']
    assert 'measurement only' in v2['measurement_note'] and v2['control_contract'] == 'objectpilot-control-v3'
    assert evaluate('--coast-frames', '2', '--probe', 'full-forward', '--out', tmp_path/'coast').returncode == 0
    coast = json.loads((tmp_path/'coast/summary.json').read_text(encoding='utf-8'))
    assert coast['behavior']['lock_coast_frames'] == 2 and coast['behavior_label'] == 'control-v3 with lock_coast_frames=2'
    assert coast['controller'] == 'stress probe: full-forward' and coast['probe'] == 'full-forward'
    rows = list(csv.DictReader((tmp_path/'coast/episodes.csv').open(encoding='utf-8')))
    assert {'hold_resets', 'hold_gaps_bridged'} <= set(rows[0])
    refused = evaluate('--model', 'policy.zip', '--control-v2', '--out', tmp_path/'refused')
    assert refused.returncode != 0 and 'control-v3' in refused.stderr and not (tmp_path/'refused').exists()
    invalid = evaluate('--coast-frames', '-1', '--out', tmp_path/'invalid')
    assert invalid.returncode != 0 and not (tmp_path/'invalid').exists()

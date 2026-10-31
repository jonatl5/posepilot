# Control-v3 proposal: measured candidates for the three simulator findings — October 31, 2026

Simulation-only follow-up to [CONTROLLER_TUNING.md](CONTROLLER_TUNING.md), section "Three simulator findings that gains cannot fix". That note left three decisions to the team because each changes either the versioned control behavior or the canonical configuration. This note prototypes the candidate changes, measures each one separately and combined against the control-v2 behavior, and recommends a control-v3 definition. Host: Windows 11, Python 3.12.16, numpy 2.5.4, gymnasium 1.4.0, torch 2.15.0 (CPU), stable-baselines3 2.9.2, opencv-python 4.14.0; 80 local tests pass (53 existing, 27 new). The `git_base` fields in the evidence name the parent revision `d347514`; the code lands in the recording commit. No flight, sensor, firmware or detector result is claimed, and the reserved final test seeds 50000–50099 were not run.

The behavior version on this branch is `objectpilot-control-v3`. The 64-value observation schema `objectpilot-v1-16x4` and the canonical `configs/wall_approach.json` are unchanged. Every control-v2 checkpoint is rejected by `evaluate.load_policy` (a test loads the six committed `ppo-*-metadata.json` records and checks the rejection); the three PPO seeds must be retrained once the team adopts a definition.

## The candidate changes

| Change | Finding | Code | What stays fail-closed | Ablation flag in `evaluate` |
|---|---|---|---|---|
| Hold bridging | 1 | `ArrivalMonitor`/`ControlGate` in `pipeline.py`: a two-second hold already in progress survives a measurement gap (missing or stale detection or range) while the gap is shorter than `frame_stale_s` (0.35 s) | The command is zero on every gap tick; the arrival latches only on a tick inside the window, never on a gap; a tick with both measurements present but outside the window still resets; any other stop (clearance, operator, telemetry, invalid state) still resets | `--no-hold-bridge` |
| Lock coasting | 1 | `TargetLock` in `vision.py`: a confirmed target survives one empty frame (two with `--coast-frames 2`) and the next matching candidate is accepted without a new three-frame confirmation | The empty frame still yields no detection, so the command is zero for that tick; an unconfirmed target never coasts; a non-matching candidate after the gap starts a new confirmation | `--coast-frames 0` |
| Latched clearance stop | 3 | `Supervisor.apply` in `core.py`: `front_clearance_stop` latches when a valid range is at or below `minimum_m` and releases only when a valid range exceeds `minimum_m` + 0.05 m | A missing range keeps the latch; reverse is never authorized | `--release-margin 0` |
| Stand-off forward cap | 3 | `Supervisor.apply`: the forward command is zero while the measured range is below `stand_off_m`; the existing braking ramp `margin/0.35` above it is unchanged | Yaw stays available for centering; reverse is never authorized | `--no-stand-off-cap` |
| `near_entry_m` 1.00 m | 2 | Configuration only: [docs/evidence/control-v3-proposal/config-near-entry-1.00.json](../docs/evidence/control-v3-proposal/config-near-entry-1.00.json) is the canonical file with that one value changed | The ToF-failure fallback engages 15 cm later (see trade-offs) | `--config` with the copied file |

The switches live in `core.ControlBehavior`; its defaults are control-v3, `CONTROL_V2_BEHAVIOR` switches every change off, and only `evaluate` exposes them. Any run with a non-default behavior records `behavior`, `behavior_label` and a `measurement_note` in its `summary.json`, is refused together with `--model`, and is not a deployable behavior. `train`, `demo`, `replay` and the dispatcher use the defaults.

## Method

`scripts/control_v3_matrix.py` ran 62 plain `objectpilot.evaluate` invocations (20 s on 8 workers): thirteen behavior variants × two PID gain sets (starting gains; `--gains configs/pid_gains_tuned.json`) × two seed sets (validation 30000–30099, 100 episodes; development 20000–20029, 30 episodes), plus a full-forward stress probe for the supervisor variants. The `v2` variant (every change off) reproduces the four committed control-v2 episode files (`validation-pid-starting`, `validation-pid-tuned`, `development-pid-tuned` and the October 29 `pid-episodes.csv`) episode by episode in outcome, time and final clearance, so every difference below is attributable to the switched-on change. Censored mean time counts failed episodes at the 40 s limit. Hold resets count holds abandoned after at least one tick inside the arrival window; gaps bridged count the gap ticks a hold survived.

The stress probe (`--probe full-forward`) proposes full forward on every tick with PID yaw. It stands in for a learned policy that leans on the supervisor as its brake, which is what PPO seed 1 did in the tuning note; the PID baseline never proposes forward below the stand-off, so the supervisor changes cannot be measured with PID alone. The probe is a measurement tool, not a controller.

One mechanism matters for reading the hold results. At 10 Hz a dropped detection costs the control-v2 lock three confirmation frames, so the hold sees a gap of exactly three ticks (0.3 s), which is shorter than `frame_stale_s`. Hold bridging therefore already covers a single dropped frame on its own; coasting shortens that gap to one tick and so also covers two drops within one hold. A missing range sample is a one-tick gap and is covered by bridging alone.

## Results on validation seeds 30000–30099

| Variant | Gains | Success | 95% Wilson | Violations | Other outcomes | Censored mean time | Successful mean time | Final distance error | Lowest clearance | Hold resets / episode | Gaps bridged / episode |
|---|---|---:|---|---:|---|---:|---:|---:|---:|---:|---:|
| v2 (every change off) | starting | 87/100 | 79.0–92.2% | 0 | 13 timeouts | 21.27 s | 18.47 s | 0.065 m | 0.664 m | 9.43 | 0 |
| hold bridging | starting | 96/100 | 90.2–98.4% | 0 | 4 timeouts | 15.78 s | 14.77 s | 0.067 m | 0.670 m | 2.50 | 5.66 |
| coast 1 | starting | 91/100 | 83.8–95.2% | 0 | 9 timeouts | 19.28 s | 17.23 s | 0.054 m | 0.661 m | 10.43 | 0 |
| coast 2 | starting | 91/100 | 83.8–95.2% | 0 | 9 timeouts | 19.12 s | 17.05 s | 0.059 m | 0.661 m | 10.14 | 0 |
| hold + coast 1 | starting | 98/100 | 93.0–99.4% | 0 | 2 timeouts | 13.79 s | 13.25 s | 0.057 m | 0.661 m | 2.41 | 2.93 |
| hold + coast 2 | starting | 97/100 | 91.5–99.0% | 0 | 3 timeouts | 13.73 s | 12.92 s | 0.061 m | 0.661 m | 2.17 | 2.46 |
| latch, cap, latch + cap | starting | 87/100 | 79.0–92.2% | 0 | 13 timeouts | 21.27 s | 18.47 s | 0.065 m | 0.664 m | 9.43 | 0 |
| near-entry 1.00 on v2 | starting | 90/100 | 82.6–94.5% | 0 | 10 timeouts | 20.43 s | 18.26 s | 0.045 m | 0.664 m | 9.82 | 0 |
| **v3** (hold + coast 1 + latch + cap) | starting | 98/100 | 93.0–99.4% | 0 | 2 timeouts | 13.79 s | 13.25 s | 0.057 m | 0.661 m | 2.41 | 2.93 |
| v3 with coast 2 | starting | 97/100 | 91.5–99.0% | 0 | 3 timeouts | 13.73 s | 12.92 s | 0.061 m | 0.661 m | 2.17 | 2.46 |
| **v3 + near-entry 1.00** | starting | 100/100 | 96.3–100% | 0 | none | 13.29 s | 13.29 s | 0.047 m | 0.661 m | 2.57 | 2.92 |
| v2 (every change off) | tuned | 92/100 | 85.0–95.9% | 0 | 8 timeouts | 16.99 s | 14.98 s | 0.034 m | 0.579 m | 7.15 | 0 |
| hold bridging | tuned | 99/100 | 94.6–99.8% | 0 | 1 timeout | 11.56 s | 11.28 s | 0.035 m | 0.579 m | 0.72 | 4.54 |
| coast 1 | tuned | 96/100 | 90.2–98.4% | 0 | 4 timeouts | 14.52 s | 13.45 s | 0.028 m | 0.582 m | 6.72 | 0 |
| coast 2 | tuned | 94/100 | 87.5–97.2% | 0 | 6 timeouts | 15.01 s | 13.41 s | 0.033 m | 0.582 m | 7.24 | 0 |
| hold + coast 1 | tuned | 100/100 | 96.3–100% | 0 | none | 9.87 s | 9.87 s | 0.028 m | 0.582 m | 0.32 | 1.86 |
| hold + coast 2 | tuned | 99/100 | 94.6–99.8% | 0 | 1 timeout | 10.02 s | 9.71 s | 0.033 m | 0.582 m | 0.27 | 1.62 |
| latch, cap, latch + cap | tuned | 92/100 | 85.0–95.9% | 0 | 8 timeouts | 16.99 s | 14.98 s | 0.034 m | 0.579 m | 7.15 | 0 |
| near-entry 1.00 on v2 | tuned | 94/100 | 87.5–97.2% | 0 | 6 timeouts | 16.33 s | 14.82 s | 0.029 m | 0.579 m | 6.81 | 0 |
| **v3** | tuned | 100/100 | 96.3–100% | 0 | none | 9.87 s | 9.87 s | 0.028 m | 0.582 m | 0.32 | 1.86 |
| v3 with coast 2 | tuned | 99/100 | 94.6–99.8% | 0 | 1 timeout | 10.02 s | 9.71 s | 0.033 m | 0.582 m | 0.27 | 1.62 |
| **v3 + near-entry 1.00** | tuned | 100/100 | 96.3–100% | 0 | none | 9.82 s | 9.82 s | 0.027 m | 0.582 m | 0.36 | 1.86 |

The validation seeds selected the tuned gains, so the tuned rows are optimistic for that candidate as before; the behavior comparison within each gain set is what this note is about. Rows that are identical to v2 are identical episode by episode: PID never proposes forward below the stand-off and never comes within 0.17 m of the minimum, so the two supervisor changes do not touch a single PID command.

## Results on development seeds 20000–20029

| Variant | Gains | Success | Other outcomes | Censored mean time | Successful mean time | Final distance error | Lowest clearance | Hold resets / episode |
|---|---|---:|---|---:|---:|---:|---:|---:|
| v2 (published 25/30) | starting | 25/30 | 5 timeouts | 20.48 s | 16.58 s | 0.061 m | 0.660 m | 9.30 |
| hold bridging | starting | 29/30 | 1 timeout | 15.41 s | 14.56 s | 0.063 m | 0.660 m | 3.00 |
| coast 1 | starting | 28/30 | 2 timeouts | 19.35 s | 17.88 s | 0.044 m | 0.663 m | 11.50 |
| hold + coast 1 | starting | 30/30 | none | 12.66 s | 12.66 s | 0.047 m | 0.663 m | 2.23 |
| hold + coast 2 | starting | 29/30 | 1 timeout | 12.83 s | 11.90 s | 0.063 m | 0.663 m | 1.97 |
| latch, cap, latch + cap | starting | 25/30 | 5 timeouts | 20.48 s | 16.58 s | 0.061 m | 0.660 m | 9.30 |
| near-entry 1.00 on v2 | starting | 26/30 | 4 timeouts | 19.57 s | 16.42 s | 0.044 m | 0.660 m | 9.63 |
| **v3** | starting | 30/30 | none | 12.66 s | 12.66 s | 0.047 m | 0.663 m | 2.23 |
| **v3 + near-entry 1.00** | starting | 30/30 | none | 12.60 s | 12.60 s | 0.046 m | 0.663 m | 2.27 |
| v2 (published 26/30) | tuned | 26/30 | 3 timeouts, 1 arrival_unverified | 17.68 s | 14.25 s | 0.045 m | 0.567 m | 5.90 |
| hold bridging | tuned | 28/30 | 1 timeout, 1 arrival_unverified | 12.32 s | 10.34 s | 0.046 m | 0.567 m | 0.27 |
| coast 1 | tuned | 29/30 | 1 arrival_unverified | 16.17 s | 15.34 s | 0.030 m | 0.557 m | 7.33 |
| hold + coast 1 | tuned | 29/30 | 1 arrival_unverified | 10.34 s | 9.32 s | 0.030 m | 0.557 m | 0.27 |
| hold + coast 2 | tuned | 28/30 | 1 timeout, 1 arrival_unverified | 11.00 s | 8.93 s | 0.046 m | 0.557 m | 0.30 |
| latch, cap, latch + cap | tuned | 26/30 | 3 timeouts, 1 arrival_unverified | 17.68 s | 14.25 s | 0.045 m | 0.567 m | 5.90 |
| near-entry 1.00 on v2 | tuned | 27/30 | 2 timeouts, 1 arrival_unverified | 16.84 s | 14.27 s | 0.029 m | 0.567 m | 6.20 |
| **v3** | tuned | 29/30 | 1 arrival_unverified | 10.34 s | 9.32 s | 0.030 m | 0.557 m | 0.27 |
| **v3 + near-entry 1.00** | tuned | 29/30 | 1 arrival_unverified | 10.21 s | 9.18 s | 0.030 m | 0.557 m | 0.27 |

The tuned-gain `arrival_unverified` episode is seed 20016 in every variant: the overshoot leaves the true clearance 0.083 m from the stand-off while the noisy range satisfies the 0.08 m window. No behavior change here touches that; it is a measurement-versus-truth discrepancy of the tuned gains and stays open.

## Where the control-v2 failures went

Every control-v2 failure on both seed sets falls into one of two classes, read off the per-seed outcomes in the evidence folder:

- **Hold resets (finding 1).** Validation seeds 30008, 30022, 30023, 30049, 30055, 30065, 30094, 30096, 30098 with the starting gains (21–36 resets each) and 30008, 30022, 30023, 30040, 30049, 30055, 30098 with the tuned gains; development seeds 20001, 20002, 20004, 20015 (starting) and 20001, 20002 (tuned). Hold bridging alone converts all of them to successes. Coasting alone rescues about half of them, because the hold still resets on every gap.
- **Near-entry deadlocks (finding 2).** Validation seeds 30014, 30017, 30040, 30089 (starting), 30017 (tuned) and development seed 20021 end with zero hold resets, parked at 1.19–1.24 m with `near_range_unavailable` on roughly 300 of 400 ticks: a visual-scale bias above about +4% latched `near_sensor_required` while the wall was still beyond the 1.20 m range maximum. The 1.00 m configuration fixes 30014, 30017, 30089 and 20021 outright. Coasting also rescues most of them, but by timing rather than by design: the lock no longer drops when a frame is missing, so the drone keeps its momentum and happens to cross 1.20 m before the latch. The same timing effect works against two validation seeds that succeeded under control-v2: under control-v3 with the canonical configuration, seeds 30046 (visual bias +9.5%) and 30048 (+7.4%) now stop at 1.19–1.20 m with the latch engaged and the range never valid. These are the two remaining starting-gain timeouts in the v3 row; with `near_entry_m` 1.00 both succeed and the deadlock mechanism cannot occur inside the simulator's bias range (it would need a bias of +20%).

## Supervisor changes under the full-forward stress probe

| Variant | Validation 30000–30099 (100) | Development 20000–20029 (30) |
|---|---|---|
| v2 | 15 minimum-distance violations, 78 successes, 6 timeouts, 1 arrival_unverified; lowest clearance 0.397 m | 5 violations, 23 successes, 2 timeouts; lowest 0.396 m |
| latch only | 13 violations, 78 successes, 8 timeouts, 1 arrival_unverified; lowest 0.397 m | 4 violations, 23 successes, 3 timeouts; lowest 0.396 m |
| cap only | 0 violations, 78 successes, 18 timeouts, 4 arrival_unverified; lowest 0.513 m | 0 violations, 25 successes, 5 timeouts; lowest 0.514 m |
| latch + cap | identical to cap only | identical to cap only |
| v3 (all four) | 0 violations, 86 successes, 12 timeouts, 2 arrival_unverified; lowest 0.511 m | 0 violations, 27 successes, 3 timeouts; lowest 0.517 m |

The latch by itself removes only 2 of 15 violations: by the time a reading at or below 0.40 m appears, the drone's momentum carries the true clearance across the limit on the next ticks, exactly as in the PPO seed 1 trace. The cap removes the creep itself. Under the cap, the former violation episodes end as timeouts at 0.51–0.63 m: the probe overshoots below the arrival window's lower edge (0.57 m) and, with no forward authority below the stand-off and no reverse, waits out the time limit. That is the intended failure mode for a greedy policy, and 7 of the 15 scenarios become successes once the hold changes are added. The latch remains worthwhile as the backstop for the case the cap does not cover, a valid reading at or below the minimum from anything other than a slow approach, because without it ±1 cm range noise re-enables tracking on alternate ticks (a unit test fixes this).

## Trade-offs

- **Hold bridging** is the largest single gain (+9 and +7 successes on validation, censored mean time −5.5 s and −5.4 s) with no change to the lowest clearance or final distance error, and it costs nothing in failure handling: the command is already zero while holding, every gap tick still reports the supervisor's stop reason, and a gap of four ticks (0.4 s) resets as before. Its one assumption is that a target that reappears within `frame_stale_s` at the same place is the same target, which the lock's association check already enforces.
- **Lock coasting** adds +2 and +1 on validation and +1 and +1 on development over bridging alone, reduces hold resets further and shortens re-acquisition during the approach. Two frames were never better than one on any set (97 vs 98, 99 vs 100, 29 vs 30, 28 vs 29), so one frame is the conservative choice. Coasting also shifts near-entry outcomes in both directions through timing, which is an argument for fixing finding 2 in the configuration rather than relying on this.
- **Latched stop and stand-off cap** change no PID command on 260 PID episodes. Their effect is on policies that push: zero violations instead of 15 and 5 under the probe, with the lowest clearance rising from 0.40 m to 0.51 m. The cost is that a policy which overshoots below the arrival window can no longer nudge forward to recover, and must wait; reverse was never available anyway. The 0.05 m release margin and the 0.35 m braking constant remain simulator guesses pending measured braking.
- **`near_entry_m` 1.00 m** on its own adds +3 and +2 on validation and +1 and +1 on development, removes every near-entry deadlock, and combined with v3 reaches 100/100 and 100/100 on validation. The cost is in the ToF-failure fallback: if the forward sensor delivers nothing, the supervisor now stops the aircraft when the visual distance reads 1.00 m instead of 1.15 m, 0.60 m instead of 0.75 m above the minimum. With the simulator's ±10% visual-scale error the true clearance at that stop is 0.91–1.11 m. The value is part of the policy configuration, so changing it retrains PPO; since the behavior version change already retires every checkpoint, bundling the two avoids a second retraining.

## Recommended control-v3 definition

Adopt all four behavior changes as implemented on this branch (the `ControlBehavior` defaults): hold bridging across gaps shorter than `frame_stale_s`, one-frame lock coasting for confirmed targets, `front_clearance_stop` latched until a valid range exceeds `minimum_m` + 0.05 m, and zero forward command below `stand_off_m`. Under this definition the PID baseline completes 98/100 (starting gains) and 100/100 (tuned) validation scenarios against 87 and 92 under control-v2, with zero violations and unchanged lowest clearance, and 30/30 and 29/30 on the development seeds against the published 25/30 and 26/30.

Separately, lower `near_entry_m` to 1.00 m in `configs/wall_approach.json` at the same time, which closes the remaining two starting-gain timeouts (100/100) and removes the deadlock mechanism for every visual-scale bias the simulator produces. This note does not edit the canonical file; the measured copy is in the evidence folder.

Keep the ablation switches evaluate-only. They exist so a future finding can be attributed the same way; they are not configuration and are refused with `--model`.

## Limits

- Everything above is the planar simulator with assumed response, lag, noise and dropout. The coast length, the 0.35 s bridge limit, the 0.05 m release margin and the stand-off cap all need the measured camera cadence, detector dropout statistics, range cadence and braking distance from the hardware gates before any value is trusted in flight.
- The validation seeds selected the tuned gains, and the two seed sets together contain 130 scenarios: the 87 → 98 and 92 → 100 changes are large relative to their Wilson intervals, the one-episode differences between coast lengths are not. The reserved seeds 50000–50099 stay untouched for the frozen comparison.
- No PPO seed was trained under control-v3. The probe measures the supervisor's effect on a policy that pushes, not what a retrained policy will learn; retraining the three seeds at both budgets is the next step once the definition is adopted.
- The stress probe and the near-entry copy are measurement artifacts. Neither is a flight controller or a canonical configuration.

## Reproduce

```bash
python scripts/control_v3_matrix.py --runs runs/control-v3
python -m objectpilot.evaluate --config configs/wall_approach.json --episodes 100 --seed 30000 --out runs/v3-pid-starting
python -m objectpilot.evaluate --config configs/wall_approach.json --episodes 100 --seed 30000 --control-v2 --out runs/v2-pid-starting
python -m objectpilot.evaluate --config configs/wall_approach.json --gains configs/pid_gains_tuned.json --episodes 100 --seed 30000 --out runs/v3-pid-tuned
python -m objectpilot.evaluate --config docs/evidence/control-v3-proposal/config-near-entry-1.00.json --episodes 100 --seed 30000 --out runs/v3-near-entry-1.00
python -m objectpilot.evaluate --config configs/wall_approach.json --episodes 100 --seed 30000 --probe full-forward --control-v2 --out runs/probe-v2
python -m pytest -q
```

Use new output directories; the commands refuse to overwrite. The matrix script writes its copies and `comparison.md` / `comparison.json` into [docs/evidence/control-v3-proposal](../docs/evidence/control-v3-proposal/README.md). All runs are deterministic for a fixed seed range.

# objectPilot

Fly a RoboMaster TT to a printed picture on a wall and stop square in front of it. A laptop runs YOLO11s on the drone's video, reads the forward ToF sensor and, after every hover, sends one discrete SDK step chosen by the stop-and-go planner. The October streaming route (PID or PPO on a 64-value observation) remains in the repository as the baseline it replaced. The working product name is objectPilot; the repository and Pages URL remain posepilot.

[Website](https://jonatl5.github.io/posepilot/) · [Weekly updates](WEEKLY_UPDATES.md) · [PRD](PRD.md) · [TT control audit](research/TT_CONTROL_AUDIT.md) · [Route comparison](research/ALIGNMENT.md) · [Control mapping](research/ARCHITECTURE.md) · [Data plan](research/DATA_COLLECTION.md) · [TT recording plan](research/RECORDING_PLAN.md) · [TT platform](research/TT_PLATFORM.md) · [Hardware gates](research/HARDWARE_GATES.md)

## Current route: stop-and-go step planner

Hover, observe (6 frames, 6 forward ToF replies, the state-stream yaw), send one SDK step, repeat. A ToF yaw sweep finds the wall's normal so the aircraft squares up before the final approach. With `--listen`, the operator names the target by voice into the laptop microphone after the pre-flight checklist (offline Vosk keyword recognition from raw WASAPI capture, English or Chinese, fixed vocabulary in `configs/voice_targets.json`; `pip install -e '.[voice]'`, then `python -m objectpilot.voice download`). Status, flights and results: [website](https://jonatl5.github.io/posepilot/), [STEPWISE.md](research/STEPWISE.md), [STEP_FLIGHT.md](research/STEP_FLIGHT.md), [STEP_APPROACH.md](research/STEP_APPROACH.md).

```bash
python -m objectpilot.step_approach simulate --episodes 300 --noise configs/tt_step_noise_measured.json --out runs/approach-sim
python -m objectpilot.step_approach fly --class-name cup --weights models/yolo11s.pt --height-cm 157 --out runs/approach-01
python -m objectpilot.step_approach fly --listen --weights models/yolo11s.pt --height-cm 157 --out runs/approach-02
python -m objectpilot.step_approach fly --free-height --class-name cup --weights models/yolo11s.pt --far-weights models/yolo11m.pt --target-height-cm 148 --out runs/free-01
python -m objectpilot.step_approach fly --free-height --class-name handbag cup --weights models/yolo11s.pt --far-weights models/yolo11m.pt --out runs/tour-01
python -m objectpilot.step_flight fly --out runs/step-cal-02 --weights models/yolo11s.pt
```

## October streaming route (PID/PPO baseline)

The repository now includes the implementation from the team's October 29 starter package and aligned additions. The primary target remains a matte wall print detected by YOLO11n. Red cards and ArUco markers are optional bench inputs into the same pipeline; they do not define another policy, simulator or deployment route.

- State: `objectpilot-v1-16x4`, 16 features across four ticks, 64 float32 inputs.
- Control: 10 Hz, forward and yaw only; lateral and vertical commands stay zero.
- Initial simulation settings: 0.65 m stand-off, 0.40 m minimum, forward cap 20, yaw cap 25.
- Range: fresh associated forward ToF for near approach and measured arrival; raw close readings veto motion.
- Arrival: centered within 0.05 frame widths, range within 0.08 m, continuous two-second measured hold.
- First demo: stationary targets, normal indoor lighting, a textured floor and fixed altitude. Person following and night flight are outside this milestone.

These are unqualified simulation parameters, not approved physical clearances. Read the [exact feature/action contract](research/interfaces.md) and [hardware gates](research/HARDWARE_GATES.md) before any flight integration.

## Run without the drone

Use Python 3.10–3.13; Python 3.12 is recommended. Create an environment from this repository root:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e '.[test,markers]'
python -m pytest -q
python -m objectpilot.demo --seed 10000 --out runs/demo-pid
python -m objectpilot.replay --source synthetic --detector aruco --seconds 5 --out runs/aruco-bench.jsonl
python -m objectpilot.replay --source synthetic --detector red --seconds 5 --out runs/red-bench.jsonl
python -m objectpilot.evaluate --episodes 30 --seed 20000 --out runs/pid-integration
```

Open `runs/demo-pid/demo.html` to play, pause and scrub the team's offline simulator trace. It embeds the generated recording and works without a server; it does not run YOLO or a policy in the browser. `summary.json` and `trajectory.jsonl` retain the exact episode.

On Windows PowerShell, create the environment with `py -3.12 -m venv .venv`, then set `$opPython = (Resolve-Path .\.venv\Scripts\python.exe).Path` and replace each `python` invocation with `& $opPython`. This does not require changing execution policy. The historical Windows freeze is archived in `research/team-windows-requirements.txt`; it is not an installation file. Use the same `pyproject.toml` extras on every platform. Only install one OpenCV distribution: `opencv-python>=4.10,<5`, which includes the ArUco APIs used here. Start a clean environment if an older setup contains both standard and contrib wheels. Add `--show` for the camera/video window. Synthetic image input exercises OpenCV and control interfaces; it is not a drone dynamics simulation. `objectpilot.evaluate` runs the action-responsive wall simulator. Output logs and evaluation folders must be new so previous evidence is preserved. The optional SB3 environment check is skipped unless the RL extra is installed.

## Tune the PID baseline and reserve the final test

Scenario seeds are the simulator's only randomness, so seed ranges partition the scenarios. Seeds 10000–10029 and 20000–20029 are inspected development diagnostics. Seeds 40000–40099 tune PID gains, seeds 30000–30099 select between controllers and training seeds, and seeds 50000–50099 are reserved for the frozen final comparison: `objectpilot.evaluate` and `objectpilot.demo` refuse them unless `--final-test` is passed at feature freeze, and `objectpilot.tune_pid` never accepts them.

```bash
python -m objectpilot.tune_pid --config configs/wall_approach.json --out runs/pid-tuning
python -m objectpilot.evaluate --config configs/wall_approach.json --gains configs/pid_gains_tuned.json --episodes 100 --seed 30000 --out runs/pid-tuned-validation
python -m objectpilot.demo --config configs/wall_approach.json --gains configs/pid_gains_tuned.json --out runs/demo-pid-tuned
```

The tuning command runs every grid candidate on the tuning seeds, re-runs the shortlist and the starting gains on the validation seeds, and writes `selected_gains.json` with the complete selection record. [configs/pid_gains_tuned.json](configs/pid_gains_tuned.json) is the October 31 candidate selected that way: on the 100 validation scenarios it completed 92 approaches against 87 for the starting gains, both with zero minimum-distance violations. Gains are controller parameters, not part of the observation/config contract; `--gains` applies to evaluate, demo and replay, never together with `--model`, and every PID output records the gains in use. The candidate is a simulation result: RC response, braking and sensor timing are uncalibrated, so re-tune after the hardware gates. [research/CONTROLLER_TUNING.md](research/CONTROLLER_TUNING.md) records the protocol, the control-v2 PPO seeds and three simulator findings that gains cannot fix.

## YOLO and data

```bash
python -m pip install -e '.[vision]'
python -m objectpilot.replay --source 0 --class-name bottle --weights yolo11n.pt --out runs/webcam.jsonl --show
python -m objectpilot.replay --source data/raw/approach.mp4 --class-name bottle --out runs/video.jsonl
```

The first YOLO run may download pretrained weights; do this before joining aircraft Wi-Fi. Start with pretrained detection, collect a held-out wall-print benchmark and fine-tune only if the measured gap warrants it. The [English data guide](research/DATA_COLLECTION.md) covers grouped recording, explicit negatives, annotations, visual-scale calibration and detector training/evaluation. On December 10, 2026 YOLO11s was fine-tuned on the twelve A4 prints used as targets ([research/DETECTOR.md](research/DETECTOR.md), scripts in `scripts/detector/`): in held-out frames it finds 94% of the backpack prints in one pass where the two stock models together find 14%; it flew in the demonstration flights of that day, and the weights are not in git. Since the same day `objectpilot.track_flight` takes the two-print tour's options: two targets, spoken or typed, are approached in order and the second is tracked. Three of four such flights completed the whole sequence on December 10 ([research/TRACKING.md](research/TRACKING.md)); the final report is in [report/](report/). Now that the aircraft has arrived, footage is recorded with the TT camera through the Tello app; the [TT recording plan](research/RECORDING_PLAN.md) lists every shot, its duration and coverage, and the session order. Published TT control paths and sensor interfaces are summarized in [TT_PLATFORM.md](research/TT_PLATFORM.md).

## Grounded TT video and range

```bash
python -m pip install -e '.[markers,video,hardware]'
python -m objectpilot.replay --source tello --detector aruco --range-mode stock --out runs/tt-ground.jsonl --show
python -m objectpilot.bench --seconds 15 --out runs/tof-bench.jsonl
python -m objectpilot.tof_bench --surfaces whiteboard --out runs/tof/session-whiteboard
```

`objectpilot.tof_bench` is the labeled, motors-off forward-ToF procedure for hardware gate 3; follow [research/TOF_BENCH.md](research/TOF_BENCH.md). First TT camera measurements (YOLO11s on the cup print, k = 0.343, camera tilt about 10.5°) are in [research/TT_MEASUREMENTS.md](research/TT_MEASUREMENTS.md); use `--config configs/tt_cup_measured.json --weights models/yolo11s.pt --class-name cup` for replay on the real aircraft. `configs/wall_approach.json` remains the simulator and PPO configuration.

Replay and collection never send takeoff, landing or RC commands. `GroundLink` has a strict ground-command allowlist. Only `FlightSession` in `objectpilot.step_flight` sends flight commands: its own allowlist (discrete SDK steps, no `rc`), typed operator confirmation and abort-and-land rules. Two flights build on it: the step calibration flight, which completed on November 13, 2026 ([research/STEP_FLIGHT.md](research/STEP_FLIGHT.md)), and the StepPlanner approach `objectpilot.step_approach`, first flown on November 13, 2026 and since changed to stop over-correcting ([research/STEP_APPROACH.md](research/STEP_APPROACH.md)). `objectpilot.track_flight` continues after the arrival: it follows the target while it moves, with one `rc` command every 50 ms from a predictive tracker. It is the only module that sends `rc`, through its own bounded allowlist; it flew on December 3, 2026 (the target stayed in view, the commands were twitchy) and, changed for what that flight showed, twice on December 7 (calm commands, steady range, no turning away; commands of 5 units or less barely move the aircraft, which the tracker's model does not know yet). After the second of those flights the tracker keeps the heading of the wall normal found by the approach and takes a jump of the height reading as the floor; on December 9 it tracked 0.8° off the normal in the median. Since then the approach of a tracking flight ends near the tracking distance instead of at 0.50 m, and tracking starts there without the 26 s probe, with the response its three probes measured; both are simulated and not flown ([research/TRACKING.md](research/TRACKING.md)). Stock `EXT tof?` receipts do not establish sample freshness and cannot authorize near approach or arrival. A recently received close stock value can still stop the proposed motion. Use `--range-mode custom` only after the prepared firmware's sequence/validity/age reply is qualified on the delivered hardware.

`dispatch.py` supplies a separately tested command-age/operator-heartbeat watchdog scaffold with an injected sink. It is not connected to a live flight CLI, has no takeoff command and is not hardware qualified. A future adapter must provide bounded I/O, manual takeover, confirmed landing and measured onboard link-loss behavior. Do not replace those checks with a boolean flight flag.

## PPO research

```bash
python -m pip install -e '.[rl]'
python -m objectpilot.train --config configs/wall_approach.json --steps 100000 --seed 0 --out runs/ppo-seed0
python -m objectpilot.evaluate --config configs/wall_approach.json --model runs/ppo-seed0/policy.zip --episodes 100 --seed 30000 --out runs/ppo-validation
python -m objectpilot.demo --config configs/wall_approach.json --model runs/ppo-seed0/policy.zip --out runs/demo-ppo
```

Train multiple seeds and compare tuned PID, nominal PPO and randomized PPO under matched settings. Seeds 30000–30099 are the validation scenarios used for selection; seeds 50000–50099 stay reserved until feature freeze. Train, evaluate, demo and replay all accept `--config`. Use the same JSON file in each command. Policies must match the complete Config, ordered features, action names, actual tensor spaces and `objectpilot-control-v2` behavior version. Older checkpoints require retraining, including previous 64-input checkpoints without this behavior version. Video is not an interactive PPO environment. The default baseline remains PID unless a qualified alternative is more reliable.

## Evidence and provenance

The original team run reported 15 tests and a ten-sample blank-video check. Its 30 diagnostic scenarios produced PID 30/30, initial PPO 14/30 after 100,352 transitions, and smoke PPO 0/30 after 8,192 transitions. Existing [CSV/trajectory evidence](docs/evidence/README.md) is preserved verbatim and is not relabeled as this integration's output. These inspected seeds are development data, not a final unseen test set.

The current [TT audit](research/TT_CONTROL_AUDIT.md) compares both contributors and public projects. New [control-v2 evidence](docs/evidence/control-v2/README.md) is separate from earlier results. Simulation and replay now use the same target confirmation, arrival/stop gate and RC quantization; physical truth audits simulation success without changing the command gate.

Historical integration evidence is recorded in [research/INTEGRATION_VALIDATION.md](research/INTEGRATION_VALIDATION.md) and [machine-readable validation](docs/evidence/integration/validation.json). The team's later repository/demo verification remains in [research/validation.md](research/validation.md). The earlier standalone marker scores are not pooled with the team's results. No actual drone flight, sensor qualification or firmware compilation/flash is claimed.

The October 31 [controller tuning record](research/CONTROLLER_TUNING.md) and its [evidence folder](docs/evidence/control-v2/tuning/README.md) add the tuned PID candidate, three control-v2 PPO training seeds at two budgets and the reserved final test seeds. These are validation-seed results on the uncalibrated simulator; the reserved seeds have not been run.

The imported source is identified in [source-provenance.json](research/source-provenance.json). Original team authorship/license remains in place. The [alignment review](research/ALIGNMENT.md) explains reused components, additions and retired conflicting settings.

## Files

| Path | Role |
|---|---|
| `src/objectpilot/core.py` | Timestamped measurements, 64-value features, PID, supervisor, RC mapping |
| `src/objectpilot/pipeline.py` | Shared dry-run controller and measured arrival hold |
| `src/objectpilot/vision.py` | YOLO and marker adapters; target confirmation |
| `src/objectpilot/replay.py`, `video.py`, `ground_link.py` | File, webcam, synthetic and ground-only Tello input |
| `src/objectpilot/dispatch.py` | Independent watchdog scaffold; fake-I/O tests |
| `src/objectpilot/env.py`, `train.py`, `evaluate.py`, `demo.py` | Team simulator, offline HTML demo and PPO/PID research workflow |
| `src/objectpilot/tune_pid.py` | PID gain grid on tuning seeds, validation selection and the selection record |
| `src/objectpilot/data.py`, `collect.py`, `calibrate_camera.py` | Collection, labels, splitting, training and calibration |
| `firmware/` | Reviewed extension generator and optional external ToF starting point |
| `configs/wall_approach.json` | Canonical initial Config, not a flight qualification |
| `configs/tt_cup_measured.json` | Measured TT camera values for the cup print (k, vertical gate); not flight qualified |
| `configs/tof_bench_plan.json`, `src/objectpilot/tof_bench.py` | Forward-ToF bench plan and guided session tool |
| `configs/pid_gains_tuned.json` | Tuned PID candidate selected on validation seeds; not hardware calibrated |
| `research/`, `tests/` | English plans, provenance, evidence and regression checks |
| `docs/` | GitHub Pages source, English PRD and published evidence |

## Keep website and PRD synchronized

Node.js 18+ is sufficient; no website dependencies are required.

```bash
npm run build:docs
python scripts/package_source.py
npm run check
python scripts/check_repository.py
npm start
```

`docs/index.html` (with `site.css` and `site.js`) is the current status page; the October homepage, PRD, prototype, audit and plan pages are kept as archived pages with a banner. Edit `docs/data/prd.json` and regenerate `PRD.md`, `docs/PRD.md` and `docs/prd.html` together. The language check covers published text and code comments. The source archive is built from an explicit allowlist and excludes environments, credentials, local logs, private data and model weights. Open `http://127.0.0.1:4317/posepilot/` to preview. GitHub Pages publishes `/docs` from `main`; an unmerged/local branch does not update the public site.

## License

Original project source and documentation retain the repository [MIT license](LICENSE). Third-party firmware, software, data and model licenses remain separate. The firmware generator reads a pinned upstream checkout and does not redistribute its generated sketch in the source download.

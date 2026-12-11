# objectPilot task list

The canonical requirements are in [PRD.md](PRD.md). A checked software task is not hardware qualification.

## Completed software preparation

- [x] Preserve the team route: stationary wall prints, YOLO, forward ToF, PID/PPO and a shared 64-value contract.
- [x] Import the linked starter source, existing simulator and data/firmware workflows with provenance.
- [x] Keep the original 30-scenario diagnostic CSVs and trajectory unchanged.
- [x] Integrate marker bench inputs, latest-frame video, camera calibration and grounded capture into the canonical package.
- [x] Add measured arrival hold, stock-ToF freshness handling and close-range vetoes.
- [x] Add a command-age/operator-heartbeat watchdog scaffold with fake-I/O checks.
- [x] Add schema, timestamp, arrival, marker, range and replay regression tests.
- [x] Provide an English data plan, hardware gates, control explanation, source archive and synchronized repository/website PRD.

## Platform research (aircraft delivered by November 5, 2026)

- [x] Summarize TT control paths, sensor/telemetry interfaces and their consequences in [TT_PLATFORM.md](research/TT_PLATFORM.md).
- [x] Choose the recording route: TT camera through the Tello app during manual flight, with a per-clip shot list in [RECORDING_PLAN.md](research/RECORDING_PLAN.md).
- [ ] Record the delivered unit's aircraft firmware, `sdk?`, `sn?`, `hardware?`, `EXT version?`, app version and expansion-controller mode (`objectpilot.tof_bench` stores the SDK replies in `session.json`).
- [x] Add read-only identity queries (`sdk?`, `sn?`, `hardware?`, `battery?`, `wifi?`, `wifiversion?`) to the `GroundLink` allowlist with tests.

## Perception data (TT camera, see [RECORDING_PLAN.md](research/RECORDING_PLAN.md))

- [x] Session 0: app recordings are 1280×720 at 11–30 fps; camera tilts down about 10.5° ([TT_MEASUREMENTS.md](research/TT_MEASUREMENTS.md)).
- [x] First screening: the backpack print fails with every pretrained size; the cup print passes with YOLO11s from 0.5 to 3.0 m.
- [x] Stand calibration ladder for cup print A: k = 0.343 (YOLO11s), recorded in `configs/tt_cup_measured.json` with `vertical_gate` 0.30.
- [ ] Re-mount the cup center at 1.47 m and confirm framing at 0.65, 1.2 and 3.0 m.
- [ ] Screen at least one more class and a held-out cup print B; record the cup A coverage, negatives and distractors listed in the recording plan status section.
- [ ] Sessions 3–4: record the room R1 (train) and room R2 (validation) flight sets, negatives, distractors and occlusions.
- [ ] Session 5: record the held-out print family, label every test frame and benchmark the pretrained detector.
- [ ] Fine-tune only if the held-out benchmark shows a useful gap.

## Simulation and controller

- [x] Tune PID on tuning seeds 40000–40099 and select on validation seeds 30000–30099; reserve final test seeds 50000–50099 (simulation only, see [CONTROLLER_TUNING.md](research/CONTROLLER_TUNING.md)).
- [x] Train three control-v2 PPO seeds at two training budgets and validate them on the same 100 scenarios.
- [ ] Decide the three simulator findings that gains cannot fix: hold resets on brief detection loss, the near-entry latch against the ToF range, and supervisor creep past the minimum clearance.
- [ ] Re-tune gains and re-select checkpoints on a measured-response simulator; run the reserved final test once at feature freeze.

## Hardware and flight

- [ ] Identify exact aircraft, firmware, expansion board and sensor orientation.
- [ ] Verify actual TT video, exposure-to-host delay and wireless behavior in a laptop SDK session (the Tello app recordings cannot measure delay).
- [x] Write the labeled forward-ToF bench procedure and tool ([TOF_BENCH.md](research/TOF_BENCH.md), `objectpilot.tof_bench`).
- [ ] Run the ToF bench on whiteboard, cup print and dark print, then decide `forward_range_max_m`, `near_entry_m` and whether custom firmware is needed.
- [ ] Compile/test firmware and validate sequence, sample age, invalid readings and query routing.
- [x] Write the step calibration flight tool: allowlist, operator confirmation, abort-and-land rules, test-world rehearsal and analysis ([STEP_FLIGHT.md](research/STEP_FLIGHT.md), `objectpilot.step_flight`).
- [x] Fly the step calibration once and re-run `objectpilot.stepsim --noise` with its `noise.json` (November 13: 72/72 commands, planner 96.7% with measured noise).
- [x] Connect `StepPlanner` to the aircraft through the guarded flight session (`objectpilot.step_approach`); full-loop simulation 97.3% with measured noise ([STEP_APPROACH.md](research/STEP_APPROACH.md)).
- [x] Fly the planner approach (November 13): 1.5 m straight and 30° to the side arrived; the oblique start over-corrected (17 fine corrections); a search among distractors missed a cup seen at frame edges below 0.45 confidence ([STEP_APPROACH.md](research/STEP_APPROACH.md)).
- [x] Reduce over-correction and fix the search: sweep span, no verify refit, hysteresis, correction budget, step learning, 30° search with candidates, 960 px inference, strafe-clearance and overshoot-safe forward rules; stand-off 0.50 m (simulated 96.3% with flight noise).
- [ ] Fly the changed planner: 1.5 m straight, 30° to the side, then a search with distractors.
- [x] Spoken target: laptop microphone, offline faster-whisper, English/Chinese vocabulary with synonyms and homophones, asked after the checklist and before takeoff (`objectpilot.voice`, `step_approach fly --listen`).
- [x] Replace free Whisper transcription with Vosk grammar keyword recognition and WASAPI exclusive capture after two voice flights misheard "cup" (6/6 recorded clips now).
- [x] Voiced-sound endpointing (keyboard clicks ignored), tiled detection for far or small targets, approach-to-confirm for weak search candidates (November 15 evening failures).
- [x] Read the raw microphone through a callback (blocking reads dropped a third of the samples) and recognize the whole recording (November 16, `approach-voice-06`).
- [ ] Fine-tune YOLO11s on TT-stream frames of the cup and bottle prints for starts beyond 2.5 m.
- [x] Free height: search on height levels (170, 110 cm), height alignment on the box, vertical limits in planner and flight layer (`step_approach fly --free-height`; simulated 98.7% with flight noise, prints at 0.60-1.75 m).
- [x] First free-height flight (November 24): `not_found`, the cup print 2.3 m away was in view and YOLO11s scored it under the threshold. Added a far model (`--far-weights models/yolo11m.pt`: 17 of 18 of those frames, was 2), a second look at sightings in few frames, and a search that looks to both sides first.
- [x] December 3: `--free-height --far-weights models/yolo11m.pt` arrived from the November 24 start (found in the second view, 23 commands, 90 s).
- [x] Two prints in one flight (`--class-name handbag cup`, or `--listen --targets 2`): survey from the start spot, first approach, crossing along the wall to the second print (`objectpilot.tour`; simulated 93% for both prints with flight noise).
- [x] December 3: two-print flight with `--close-m 0.25` arrived at both prints from a start facing the wall (close-in ended at ToF 0.28 m); two starts not facing the wall went for a `handbag` box at 0.32-0.35 that was not the print ([STEP_APPROACH.md](research/STEP_APPROACH.md)).
- [ ] Survey: count a sighting under 0.45 as weak and prefer the more confident sighting; then fly the starts not facing the wall again, and `--listen --targets 2`.
- [x] Close-in at the first print of a two-print flight (`--close-m 0.15`): two ToF-measured steps from 0.60 m; simulated end distance 17.6 cm on average, SD 3.0 cm, never under 9 cm; 2 of 900 flights stopped by the flight layer.
- [ ] Fly the close-in at `--close-m 0.15`; measure how far the propeller guards reach ahead of the lens and bench the forward ToF from 0.10 to 0.25 m.
- [ ] Fly `--free-height --far-weights models/yolo11m.pt` with prints at about 65 and 150 cm ([STEP_APPROACH.md](research/STEP_APPROACH.md)); then decide the camera tilt and whether to scale the box-height thresholds to the SDK stream (x0.75).
- [ ] Beyond about 2.7 m the pretrained detectors do not find the prints: fine-tune on flight frames if the demo needs that range.
- [x] Fly with `--listen`: "cup" recognized at confidence 1.0 on the second attempt, then arrived (November 16, `approach-voice-07`).
- [ ] Try the spoken target with other voices, in the demo room, and with propeller noise nearby.
- [ ] Screen detection against viewing angle (0–65°) and the bottle and third prints on the stand.
- [ ] Measure physical command response, stopping drift, body/sensor offsets and battery effects.
- [ ] Integrate one qualified flight sink, operator controls, confirmed landing and onboard link-loss behavior.
- [ ] Complete repeated supervised PID approaches and record all failures/interventions.
- [ ] Compare calibrated controllers only after the hardware gates pass.
- [ ] Evaluate optional external ToF only if the built-in sensor measurements justify it.

## Delivery

- [ ] Select the most reliable qualified configuration at feature freeze.
- [ ] Preserve model/configuration, calibration, validation/test splits, logs and limitations.
- [ ] Keep dated evidence, progress pages and PRD statuses aligned after each implementation change.

## TT control alignment audit

- [x] Compare official TT SDK and public TT/Tello projects with our detection/action contract.
- [x] Reconcile both contributors: shared target confirmation, measured arrival gate, RC quantization and calibration config.
- [x] Version controller behavior and reject incompatible PPO checkpoints.
- [x] Retire the conflicting root dependency snapshot; retain the original under research.
- [x] Add cross-path regression tests and Windows/Linux CI with resolved environment artifacts.
- [x] Retrain multiple PPO seeds under control-v2 (three seeds, two budgets, validation seeds 30000–30099).
- [ ] Qualify actual TT response.

## Continuous tracking after the arrival ([TRACKING.md](research/TRACKING.md))

- [x] Write the predictive tracker (`objectpilot.track`), its test world (`objectpilot.tracksim`) and the flight loop with the `rc` probe (`objectpilot.track_flight`); simulated December 3, 2026 with an assumed `rc` response.
- [x] First tracking flight, December 3, 2026 (`runs/track-02`): all four signs correct; speed per unit, delay and lag of the response and the video delay read from the log and put into `TrackConfig` and `tracksim.Response`. Left/right was not measured (the target was moved during the probe).
- [x] Change the tracker for what that flight showed: delayed self-motion model, steering by the commands already sent, box choice by size, no turn after a loss in mid-image, arrival framing held, probe with warm-up; simulated again.
- [x] Second tracking flight with the changed tracker, December 7, 2026 (`runs/track-04`): tracked for 30 s; the probe measured left/right at 1.2 cm/s per unit. The approach took 92 s, 35 s of it in sideways centering that did not converge; tracking flights now accept 10 cm at the arrival.
- [x] Analyse the tracking rows of `runs/track-04`: reversals 0.1–0.3 a second against 0.6–1.6, range estimate 0.88–0.96 m, no turn after a loss, the target followed to the right, to the left and 28 cm down.
- [ ] Commands of 5 units or less barely move the aircraft, and the tracker's model of its own motion counts them in full (December 7: 14° modelled, 2° turned): give the model and the command a dead band, and measure it (a second command size in the probe, or from the logs).
- [x] `runs/track-05` (December 7, second flight): the probe left the aircraft 9° off the wall normal and tracking kept that heading; the state height jumped by up to 60 cm in 0.25 s (something under the aircraft) and the up/down command went to its cap. Changed the same day: the tracker's frame and heading are the wall normal of the approach, the probe turns back to it, and a jump of the height reading is taken as the floor; simulated.
- [x] Fly the December 7 changes, December 9 (`runs/track-06`): heading 0.8° off the wall normal in the median, 7.8° at most. The approach took 23 commands, 10 of them to reach 0.50 m within 5 cm before tracking stepped back to 0.85 m.
- [x] End the approach of a tracking flight near the tracking distance (0.80 m within 20 cm, height within 10 cm); in the test world 18 commands and 46 s in the median from the first sighting to the probe, against 22 and 56.
- [x] `runs/track-09` and `runs/track-10` (December 9, another room, yellow cup print) found no target: one search was interrupted after three views; in the other `ccw 30` turned 93° and the target fell between two views. The search now makes up a turn that missed, by the IMU yaw (`stepwise.py` in this checkout; tested, not simulated, not flown).
- [x] Skip the rc probe unless `--probe` is given (December 9): the flight uses the median response of the three probes; in the test world a flight takes 80 s in the median instead of 105 s and tracks the same.
- [x] Fine-tune the detector on the twelve A4 prints (December 10, [DETECTOR.md](research/DETECTOR.md)): `models/yolo11s_prints.pt` finds 94% of the backpack, 94% of the bottle and 98% of the cup prints in held-out frames in one pass at 640, against 14%, 70% and 93% for the two stock models together; `--single-pass` uses it alone.
- [x] Join the two-print tour to tracking (December 10): `track_flight` with `--targets 2` approaches the first print, then the second, and tracks the second; 99 of 100 simulated flights for each of two motions. The tour's commit is merged into this checkout by hand (three files had conflicts).
- [x] Fly the demonstration, December 10 (`runs/demo-01`): two spoken targets, both reached, the second tracked for 30 s. 94 s from the climb to tracking, 39 s of it in the looks after the commands, 18 s in the two ToF sweeps and 12 s in sideways centering at the first print.
- [x] Fly the two changes made after `runs/demo-01`, December 10 (`runs/demo-03`): 80 s from the climb to tracking against 94 s; the look after a command 0.55 s against 1.05 s. In tracking the print was raised to 2.0 m and the aircraft stayed at its 190 cm limit.
- [x] Fly with `--track-max-height-cm` and the wider floor rule, December 10 (`runs/demo-04`, limit 220 cm): the aircraft followed the print up to a height reading of 224 cm and down to 145 cm. One floor change of 0.23 m was taken where the reading rose 21 cm in a third of a second; its cause is not known.
- [ ] Find out what the height reading did at 12.2 s of tracking in `runs/demo-04` (203 to 224 cm in a third of a second, then 214 cm), and why the up/down command reversed 1.2 times a second in that flight.
- [ ] The two ToF sweeps of `runs/demo-01` put the wall normal 11° apart on one wall; find out which is right (the tracking frames show how square the view was).
- [ ] Fly with `--weights models/yolo11s_prints.pt --single-pass` (`runs/track-15`): the arrival near the tracking distance, the changed search and the start without the probe are also unflown or not yet looked at (`runs/track-12` to `runs/track-14` are not analysed).
- [ ] Real frames of the prints that were only ever pasted from the PDF (among them the white cup and the clear bottle), and of every print in the December 9 classroom. Before that, check that the detector boxes the yellow cup print at all, on a frame that shows it whole: no log so far has one.
- [ ] Analyse the tracking rows of `runs/track-06`: 3.8 s without the target, distance behind it.
- [ ] Analyse the rest of `runs/track-05`: distance behind the target, the 89 ticks in `hold`, the yaw commands of up to 60 units.
- [ ] The detector gave 10 results a second on December 7 against 20 on December 3; log its time per frame and find the cause.
- [ ] The planner's two-step correction below 20 cm assumes both steps fall short alike; on December 7 the 20 cm strafes travelled 15–17 cm and the longer ones their full length (`stepwise._sideways`).

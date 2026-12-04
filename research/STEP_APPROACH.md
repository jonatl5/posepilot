# Planner approach flight

Status, December 3, 2026, evening: the arrival took 77 s from the climb to the stand-off, more of it in looking than in moving. `--fast` (one long step from far away, shorter looks) is built and simulated and has not flown; see [where the time went](#december-3-where-the-time-went-and---fast).

Status, December 3, 2026: the free-height flight with the far model arrived on its first complete attempt (`runs/free-2026-11-24/03-93cm-2.3m-part2`); see [the December 3 flight](#december-3-the-changed-flight-arrived).

Status, November 24, 2026: `--free-height` (search on height levels, then height alignment on the box) flew once and found nothing: the cup print, 2.3 m away, was in view on both levels and YOLO11s scored it under the threshold in all but 2 frames. The detection far from the print, the search order and the handling of a print seen in few frames were changed the same day and have not flown; see [Free height](#free-height-november-24-2026). The SDK stream turned out to have a 41.8 degree vertical field of view, not the 32 degrees of the app recordings.

Status, November 16, 2026: the first planner flew on November 13; it reached the print but over-corrected and missed a print during one search. The changed planner flew on November 15 and 16 and arrived four times from starts facing away: it no longer over-corrects, searches in 30° steps with lower-confidence candidates, and stops 0.50 m from the wall. Two 2.5 m searches found no cup; detection now also searches image crops (see November 15, evening). Spoken target selection (`--listen`) first worked in flight on November 16 (`approach-voice-07`, second attempt), after three kinds of failure: a gated microphone, a keyboard click ending the recording, and a raw capture that dropped a third of its samples. The recorder now reads through a callback and recognizes the whole recording.

`objectpilot.step_approach` connects `StepPlanner` ([STEPWISE.md](STEPWISE.md)) to the aircraft. It reuses the guarded `FlightSession` of the step calibration flight ([STEP_FLIGHT.md](STEP_FLIGHT.md)): the same allowlist, pre-flight checks, typed `fly` confirmation, takeoff, climb and abort-and-land. After the climb the planner takes over. Each hover gives one observation: 6 frames through YOLO, 6 `EXT tof?` replies and the state-stream yaw. The planner chooses one SDK step command, the aircraft executes it and stops, and the loop repeats until the planner reports `arrived`, `not_found`, `range_unavailable` or `timeout`. Then the aircraft lands.

## Safety layers

| Layer | Rule |
|---|---|
| Allowlist | Moves of 20–100 cm, turns of 1–90°, `takeoff`, `land`, `stop`, `speed`, queries. A planner command outside it aborts the flight (`planner_command_refused`) and lands. |
| Planner (minimum 0.35 m) | ToF under 0.40 m → `back 20`. A forward step must end at least 0.43 m from the wall, and at least 0.38 m if it overshoots by 30%. No strafe closer than 0.70 m: back off first. A target lost inside the stand-off → `back 20` before turning. At most 90 commands and 250 observations. |
| Flight layer | ToF under 0.32 m → `back 20` and land; a `forward` that would end under 0.32 m is refused and lands; battery under 25%; state packet older than 1.5 s; height outside 40–230 cm; more than 5 `error` replies or 2 timeouts; 4 minutes in the air. A takeoff answered with an error (for example `error, high temp`) means the motors never started: the flight ends as `takeoff_refused` without landing commands. |
| Aircraft | If the aircraft descends below 40 cm on its own (no `down` sent), the flight ends as `aircraft_descending_on_its_own` with the battery level and lands. On November 15 the TT did this at 32% battery: it started descending by itself and answered the next turn with `error Not joystick`. |
| Operator | Ctrl+C stops (`stop`) and lands at any time. If the program dies, the aircraft lands by itself 15 s after its last command. Planner waits longer than 8 s send `battery?` so a long hover does not trigger that timeout. |

## Setup

- The same room setup as the calibration flight: lit, textured floor, propeller guards, nobody within 2 m of the path, firewall prompt allowed, the Tello app closed, `models/yolo11s.pt` present.
- **Flight height:** the camera tilts 10.5° down, so at a stand-off of s metres the print center should sit 100·s·tan 10.5° cm below the lens: 9 cm at 0.50 m. The checklist prints the matching print-center height. For the cup print at 148 cm, use `--height-cm 157`. The planner corrects height itself only beyond 0.8 m, and at most twice.
- **Battery:** pre-flight requires 40%. At low charge the battery falls fast: 51% → 24% in 55 s on November 13. An approach takes 35–90 s, and the flight lands at 25%. Starting below about 55% risks a landing before arrival.
- **Heat:** the TT refuses takeoff with `error, high temp` after a long time powered on with video. Power it off for a few minutes or cool it.
- Start on the floor 1.5–3 m from the wall, within about 45° of the print's normal. Clear path; nothing else within 1 m of the line to the print.

```bash
python -m objectpilot.step_approach simulate --episodes 300 --noise configs/tt_step_noise_measured.json --out runs/approach-sim
python -m objectpilot.step_approach fly --class-name cup --weights models/yolo11s.pt --height-cm 157 --out runs/approach-01
python -m objectpilot.step_approach summary runs/approach-01/flight.jsonl
```

Options:
- both modes: `--stand-off-m` (0.50) and `--minimum-m` (0.35); the flight aborts 3 cm inside the minimum, and the stand-off must be at least 12 cm beyond the minimum. Also `--max-seconds` (240).
- both modes: `--min-battery-takeoff` (40, with `--free-height` 50; at least 35).
- both modes: `--fast` (one forward step of up to 100 cm at 50 cm/s while the print is far, coarse centering and levelling there, looks that end after three agreeing frames; see December 3). In `fly` the shorter looks need `--far-weights`.
- `fly`: `--confidence` (0.25: the detector threshold for search candidates; the planner still confirms at 0.45), `--imgsz` (640), `--far-weights` and `--far-imgsz` (a second model for the unseen or small target, see the November 24 flight) and `--no-frames`.
- `simulate`: `--episodes`, `--seed` (60000 or higher), `--noise`, `--height-cm` (154 for the test world's 145 cm prints) and `--keep-logs`.

`fly` writes:
- `flight.jsonl`: every command with the planner's phase and reason, every planner decision, observation and state packet
- the observed frames
- `summary.json`: outcome, commands by phase and reason, waits, the closest ToF reading, the final box, range and yaw, and `time`: the seconds spent in commands and in the looks after them

## Free height (November 24, 2026)

Until now the flight height was fixed by hand from the print's taped height (`--height-cm`). With `--free-height` the print may hang anywhere from 50 to 180 cm above the floor:

1. **Fixed search pattern.** Twelve views 30 degrees apart on each height level: 170 cm, then 110 cm (`--search-heights`). On the first level the aircraft looks 30 degrees to the left of the start view, then 30 degrees to the right, then turns on clockwise: the operator sets it down roughly facing the wall. A label seen in fewer than half of a view's frames is not dropped: the aircraft centers on it and looks again, and a second sighting makes it a weak candidate (two 40 cm steps toward it, then confirmed or rejected). The stream looks from 9 degrees above to 32 degrees below the horizon. From 170 cm at 1.5 m it holds print centers from about 85 to 185 cm; from 110 cm, about 25 to 125 cm. Farther back the first level reaches lower (by geometry to about 20 cm at 2.5 m; detection that low in the frame is untested). Nothing on the last level: `not_found`.
2. **Height alignment on the box** (`level`). Once the print is yaw-centered, the planner works out how far the print is below the lens: `range x tan(11.5 degrees + angle of the box below the image center)`. The range is the forward ToF when it is valid, otherwise `0.246 / box height`. It then climbs or descends until that equals `stand-off x tan 11.5 degrees` (10 cm at 0.50 m), which puts the print on the image center at arrival. Tolerance: 6% of the range, at least 5 cm. Moves longer than 60 cm are split; corrections under the SDK's 20 cm minimum overshoot by 20 cm and return. A box cut at the top or bottom edge moves at least 20 cm that way.
3. **The approach as before**: forward steps, ToF sweep, strafe, stand-off. The height is checked again in the final phase with the ToF range, and arrival is held only when the print is level.

Height limits: the planner never commands a vertical step ending outside 60-190 cm (`--min-height-cm`, `--max-height-cm`). The flight layer refuses a vertical step that would end outside 50-210 cm (`vertical_blocked`, lands) and aborts outside 40-220 cm. No vertical move is made closer than 0.45 m to the wall. Pre-flight requires 50% battery (`--min-battery-takeoff`); a two-level search plus the approach can take 3-4 minutes, so start those at 70% or more. The time limit is 300 s.

```bash
python -m objectpilot.step_approach simulate --free-height --episodes 300 --noise configs/tt_step_noise_measured.json --out runs/free-sim
python -m objectpilot.step_approach fly --free-height --class-name cup --weights models/yolo11s.pt --far-weights models/yolo11m.pt --target-height-cm 93 --out runs/free-2026-11-24/03-93cm-2.3m
```

`--target-height-cm` is the tape-measured print-center height. It is written to the log for the summary and never used for control.

### First flight, November 24: the cup print was in view and not detected

`runs/free-2026-11-24/01-100cm-straight-1.8m`: YOLO11s, frame + four crops at 640, threshold 0.25. The flight turned once at 166-170 cm and once at 112-117 cm (12 turns each, `down 56` between them) and ended `not_found` 108 s after takeoff. The battery went from 77% to 50% (13.5% per minute), and the next start was refused at 49%.

- **Where the print was.** The whiteboard held five prints. The cup's center was about 94 cm above the floor (taped: about 90-100 cm) and 2.35 m from the aircraft, 43 degrees left of the start view. Both numbers come from the frames: the descent of 56 cm moved the cup by 225 px, and both levels give the same height (93 and 95 cm) with the 11.5 degree tilt. The cup's box was 0.061 x 0.105 of the frame (58 x 76 px): 0.105 x 2.35 m = 0.247, the planner's 0.246.
- **It was in view four times**: twice from 170 cm (0.63-0.65 down the frame, as planned), once centered from 112 cm, once cut by the left edge. The flight detector found it in 0, 0, 2 and 0 of 6 frames. The 2 frames (0.28 and 0.54) were under the planner's half-of-the-frames rule, so the search turned on.
- **The vertical steps worked**: `up 96` 74 to 168 cm (98%), `down 56` 166 to 112 cm (96%).

The same 168 frames offline, threshold 0.25, counting the 18 frames of the three views with the whole cup:

| Detector | Frames with the cup (of 18) | Time per frame |
|---|---|---|
| YOLO11s, 640, frame | 0 | 0.06 s |
| YOLO11s, 640, four crops (with the frame: as flown) | 2 | 0.28 s |
| YOLO11s, 960, frame | 0 | 0.12 s |
| YOLO11s, 1280, frame | 3 | |
| YOLO11s, 640, nine half-frame crops | 9 | 0.50 s |
| YOLO11s, 960, four crops | 10 | 0.47 s |
| **YOLO11m, 960, frame** | **17** (median 0.46) | 0.31 s |
| YOLO11m, 640, four crops | 18 (median 0.67) | 0.57 s |
| YOLO11n, 640, nine half-frame crops | 0 | |

No YOLO11s or YOLO11m setting put a cup box of 0.25 or more anywhere else in the 168 frames. The detector was too small for a 58 x 76 px print; the same threshold works with YOLO11m.

YOLO11m at 960 on the frames of earlier flights, against what each flight logged:

| Flight | Frames with the cup: flight, YOLO11m | |
|---|---|---|
| November 13, 30 degree start | 168, 168 | no view lost |
| November 13, search | 120, 120 | no view lost |
| November 15, arrivals 03 and 04 | 86, 84 and 84, 85 | no view lost |
| November 15, 2.5 m search 07 (`not_found`) | 0, 12 | two views with 6 of 6 frames (0.54-0.58), about 2.7 m |
| November 15, search 06 (interrupted) | 0, 0 | about 3.3 m: best score 0.11 |
| November 16, arrival `approach-voice-06` | 138, 138 | no view lost |
| November 16, arrival `approach-voice-07` | 146, 141 | at about 3 m neither is reliable; **at arrival, with the box cut by the top edge, 6 of 6 became 0 of 6 in one view** |

Changes made after this flight (simulated and checked on these frames; flown on December 3, see below):

- **`--far-weights models/yolo11m.pt`.** While the target is unseen or small (box under 0.2 of the frame height), every frame goes through YOLO11m at 960 and through the first model at 640, in place of frame + four crops: 0.37 s per frame, was 0.28 s. Once the box is larger, only the first model runs, as in every arrival so far. YOLO11m alone is not used because of the November 16 view above. Without the option the detection is unchanged.
- **A sighting in fewer than half the frames is looked at again** (`glimpse`, reason `search_glimpse`), as in step 1 above.
- **The search looks to both sides first** (`search_both_sides`) and no longer ends on a second look at the start view: 12 views per level, was 13. The cup of this flight is in the second view.
- Both are on with `--free-height` only; the fixed-height flight searches as flown. 40 degree steps were simulated and left out: 14 of 1200 flights `not_found`, against 5 with 30 degrees.
- `--min-battery-takeoff`.

One search view takes about 3.7 s (turn 1.1 s, settle 0.5 s, six frames 1.7 s, ToF 0.4 s), about 4.2 s with the far model: 50 s for a level with nothing on it. The reliable range of YOLO11m on these prints is about 2.7 m; from farther away, start closer or fine-tune a detector on flight frames. YOLO11m on four crops at 640 reaches a little farther (at about 3 m on November 16: 77 of 96 frames, against 54 for the frame at 960 and 50 as flown) but takes 0.57 s per frame; it is not built in.

Replayed through the detectors and the planner (`runs/free-height/replay_views.py`, local), the two views from 170 cm now give a box in 6 of 6 frames (0.47 and 0.49) and the decision `face`; as flown they gave nothing.

### December 3: the changed flight arrived

`fly --free-height --far-weights models/yolo11m.pt --target-height-cm 93`, the cup print as on November 24, two starts:

| Flight | Outcome | Search | Height | Commands, time, battery |
|---|---|---|---|---|
| `03-93cm-2.3m` | stopped by the operator after 39 s | found in the second view (the look to the left) | `down 60` 168 to 110 cm | 6, 82% to 66% |
| `03-93cm-2.3m-part2` | **arrived**: ToF 0.51 m, box 0.009 from the image center vertically | found in the second view, 6 of 6 frames, 0.72 | `down 38`, `down 31` before the approach, `down 26` + `up 20` at 0.75 m | 23, 90 s after takeoff, 58% to 46% |

- The far model saw the cup (box height 0.085, about 2.9 m by the 0.246 rule) in every frame of the view that found it.
- Vertical steps reached 89-97% of the command; the 20 cm return step reached 15 cm.
- The hovers imply a print center of 87.6 cm (13 hovers, 86.7-88.9) against the taped 93 cm. On November 13-16 the implied height was 3-6 cm above the tape, so this is not one fixed offset; the tilt and the tape reading are still not separated.
- Box height x ToF at arrival: 0.444 x 0.512 = 0.227, against 0.246 at 0.8-1.2 m.

### December 3: where the time went, and `--fast`

The arrival was slow to watch. From the end of the climb to the stand-off it took 77 s (`summary.json`, `time`):

| | Count | Seconds |
|---|---|---|
| Commands | 23 | 35.2 |
| Looks after them | 25 | 41.4 |
| of them with the print small or unseen (both models on every frame) | 11 | 29.0 |

- The planner's own decision takes under a millisecond. The time between two commands is the look: 0.5 s to settle, six frames through the detectors, six ToF replies.
- A look with the print small took 2.6 s (six frames through YOLO11m at 960 and YOLO11s at 640, 0.37 s each); with the print large, 0.95 s.
- A move took about 0.9 s + distance / 32 cm/s at the flown `speed 30`; a turn about 0.45 s + angle / 50 degrees/s.
- From 2.9 m (by the box height) the planner flew `forward 50` three times with a look after each before the forward ToF read a range.
- Eight of the 23 commands (about 21 s) were corrections near the wall under the SDK's 20 cm minimum, flown as an overshoot and a return.

`--fast` changes three things. Without the option the flight is as flown.

1. **Shorter looks while the print is small** (`fly`, with `--far-weights`). Once one frame holds the target, the far model follows it in a 640x480 crop around the last box in place of the whole frame at 960: 0.13 s per frame. A crop without the target sends that frame through both models again. The look ends after three frames that agree (the box within 0.03 of the frame in position and 15% in height, confidence 0.45 or more); otherwise it uses all six. The look after takeoff uses one frame. The ToF replies and the 0.5 s settle are unchanged.
2. **One long forward step from far away.** With the box whole, in every frame of the look, and the label `cup` (the print 0.246 was measured on), the planner flies to where the forward ToF takes over: `0.246 / box height - 1.20 m`, at most 100 cm (the allowlist's limit), when that is longer than the usual 50/40/25 cm. Forward steps of 60 cm or more fly at `speed 50`; the flight layer sends `speed 30` again before any other move and aborts (`speed_not_restored`) if that is refused.
3. **Coarse aim before the range is known.** Before a forward step without ToF range, yaw centering within 0.10 of the frame (was 0.05) and height within 12% of the range (was 6%). The final phase levels and centers as before. On December 3 a 13 cm height error at 1.9 m cost `down 33` + `up 20`.

Checked without flying:

- **The December 3 frames through the new look** (`runs/free-height/replay_observe.py`, local, real models): ten of the eleven small-print looks end after three or four frames, 0.6-1.0 s of detection against 2.1-3.3 s; 18.8 s of detection over the flight's looks, against 38.0 s. The boxes agree within 0.01 in ten looks. In the eleventh the detectors gave two boxes for the print, the cup (height 0.080) and a taller one (0.133): as flown the taller one won, in the crop the cup, as in the looks before and after it (0.083-0.086). That look used all six frames because they did not agree.
- **Simulation**, full flight loop, seeds 60000-60599, flight-measured noise, free height. The time is an estimate from the timings above (1.25 s for a shortened look), not the simulator's clock:

| Variant | Success | Commands (median) | Estimated time (median, 90th percentile) | Closest to the wall |
|---|---|---|---|---|
| As flown | 97.3% | 26 | 80 s, 115 s | 0.315 m |
| `--fast` | 97.2% | 24 | 70 s, 102 s | 0.374 m |
| `--fast`, the 0.246 rule reading 25% long | 97.5% | 24 | 68 s, 109 s | 0.392 m |
| `--fast`, moves 10% long | 97.0% | 23 | 66 s, 105 s | 0.342 m |
| As flown, moves 10% long | 96.7% | 24 | 73 s, 113 s | 0.330 m |
| `--fast`, both errors | 97.8% | 24 | 70 s, 106 s | 0.323 m |

- The long step is sized so that a range 25% short of the estimate and a step 15% long still end 0.5 m from the wall. The December 3 arrival gave 0.227 for box height x ToF: the rule reads about 8% long.
- For a start like December 3 (2.9 m by the box height, the print 40 degrees to the side) the estimate is 52-55 s in place of 77 s.

Tried and left out: a lateral tolerance of 6 cm in place of 4 (simulated success 97.0% to 92.3%), a height tolerance of 7 cm in place of 5 (1 s), a settle shorter than 0.5 s (the first frame after the settle is still off by 0.005 of the frame in the median, five times the noise of the later frames).

Not built: no look between the two moves of an overshoot-and-return pair (about 1 s per pair), small sideways and vertical corrections in one `go x y z` command, and a range from how much the box grows over a known forward step, which a real object without a measured 0.246 will need.

### What the November 13-16 logs say about the camera and the height

89 hovers with a complete box, forward ToF and downward ToF (analysis scripts: local, under the ignored `runs/free-height/`):

- **The SDK stream is not the app recording.** The stand clips of November 5-7 were Tello-app recordings, 1280x720: a 16:9 crop with a 32 degree vertical field of view. The flights use the SDK stream, 960x720 (4:3). In the stream, box height x ToF range is **0.246** for the cup print, against 0.328 on the stand: exactly 0.75. The stream's vertical field of view is therefore about **41.8 degrees** at the 54 degrees horizontal measured from the November 13 turns. The test world's camera and the planner's `vfov_deg` now use that; `stepsim.app_camera()` keeps the stand model for `stand_check()`.
- **k = 0.343 does not apply to the stream; the stream value is 0.246.** `StepPlanner` never used k for ranging. It is used now only in step 2 above, beyond ToF range.
- **The box-height thresholds were chosen at the app scale.** `forward` 50/40/25 cm below box heights 0.15/0.22, `sweep_box_h` 0.26 and `near_box_h` 0.33 correspond in the stream to ranges 25% shorter than intended (1.64/1.12 m, 0.95 m, 0.75 m). The flown values are unchanged. In simulation, scaling them by 0.75 raises fixed-height success with flight noise from 97.0% to 99.3% (direct planner, stand-off 0.50 m); decide after the free-height flights.
- **Height from the image is consistent.** Lens height, forward ToF and box position give the print-center height with a scatter of 1.4 cm over all 89 hovers (151-154 cm per flight for a print taped at about 148 cm). The camera tilt in hover fits 11.5 degrees with the 41.8 degree field of view; tilt and print height cannot be separated well from one print height, which is what the free-height flights will measure.
- **Vertical steps are accurate.** `up` 69-90 cm reached 96-99% of the command (12 climbs), `up`/`down 20` reached 16-18 cm (4 steps), and the hover height varied by 0.8-2.1 cm (SD) within a flight.
- **At the fixed height the print arrived high in the frame.** The final box center was 0.12-0.29 above the image center in all six arrivals, and the box top was within 2% of the top edge in three.

### Simulation

Full flight loop, seeds 60000-60299, stand-off 0.50 m, SDK-stream camera. Free height: every print hangs at its own height between 0.60 and 1.75 m, and success also requires the lens within 8 cm of the height that centers the print. The free-height rows use the search as changed after the first flight.

| Mode, noise | Success | 0-15 / 15-30 / 30-50 degrees | Height error (median, largest) | Commands | Time (median, longest) |
|---|---|---|---|---|---|
| Fixed 154 cm, default | 94.3% | 100 / 97.1 / 86.5% | 3.9 cm (not scored) | 18 | 62 s |
| Fixed 154 cm, flight-measured | 96.3% | 96.7 / 99.0 / 93.3% | 5.6 cm, 14.4 cm (not scored) | 23 | 76 s, 157 s |
| **Free height, default** | 94.7% | 98.9 / 97.1 / 88.5% | 2.1 cm, 5.3 cm | 20 | 72 s, 118 s |
| **Free height, flight-measured** | **97.7%** | 100 / 97.1 / 97.1% | 2.1 cm, 5.0 cm | 25 | 86 s, 204 s |

- The search changes do not move the simulated result: over seeds 60000-60899 with flight-measured noise, 97.6% with the plain turn and 97.6% with both sides and glimpses (3 and 2 `not_found`; target found after 7.2 s and 6.6 s on average). With the plain turn the two free-height rows were 95.3% and 98.7%. The test world's detector is more reliable than YOLO11s was on November 24, so it cannot show what the far model changes.
- With the app-scale camera the fixed-height numbers were 98.0% and 96.3%. The default-noise drop is in the 30-50 degree starts (see the thresholds above).
- Flight-measured noise, 192 more flights with the cup print at 0.55-1.78 m, starts at 1.5 and 2.5 m, facing the wall or turned away: all 192 arrived within 5 cm of level, 191 inside every tolerance (one was off to the side). Prints at 0.65 m and lower were found on the second level when the start was 1.5 m from the wall.
- The planner's tilt set 3 degrees wrong, or its 0.246 set 25% wrong: 96.0% each (direct planner, stand-off 0.65 m; 97.3% with both right). The box closes the loop near the wall, where neither matters.
- Not modeled: detection near the top and bottom image edges and at steep vertical viewing angles, drift during vertical moves, and anything under the aircraft that changes the downward ToF reading.

### Flights to make next

Every flight with `--far-weights models/yolo11m.pt`. Tape-measure the print center each time and pass it as `--target-height-cm`. Keep the floor under the path clear: a chair or table changes the downward ToF height.

| Flight | Print center | Start | What it shows |
|---|---|---|---|
| 1 | the cup as it hangs (about 93 cm) | the November 24 spot: about 2 m from the wall, the cup 40 degrees to the left | The same flight again: found in the second view from 170 cm, a descent of about 60 cm, then the approach |
| 2 | the same | 1.8 m in front, facing the print | Alignment alone, without a search |
| 3 | the same | 1.8 m, turned away | The long way round: 6 or 7 views |
| 4 | about 65 cm | 1.5 m in front, facing the wall | Out of view from 170 cm: twelve views, descent to 110 cm, second level (battery 70% or more) |
| 5 | about 150-170 cm (170 only under a ceiling above 240 cm) | 2 m in front | Climb after the search |
| 6 | the cup as it hangs | the December 3 spot, with `--fast` | The same flight against 77 s: one `forward` of 60-100 cm at `speed 50`, `+focus` looks of about 1.2 s. Keep the line to the wall clear |

Each `summary.json` (and the lines printed after landing) holds a `vertical` block:
- every vertical step with the downward-ToF height before and after it, and the share of the command it reached
- the height the target was found at, and the height range flown
- the print-center height the hovers imply, and its difference from the taped height. The same difference at every print height means a height or tape offset; a difference that grows as the print gets lower means the 11.5 degree tilt is off
- `final_ey`: the box center against the image center at the last look (0.1 is about 4 cm at 0.50 m)

## Spoken target

The TT has no microphone, so the operator names the target into the laptop. With `--listen`, the flight asks after the typed `fly` confirmation and before takeoff:

1. Press Enter, then say the target: a single word such as "cup", or a sentence, in English or Chinese. Or type it.
2. The laptop microphone records from Enter until 1 s of silence after speech, at most 6 s. Speech counts as started on **voiced** sound only: two 30 ms blocks with a pitch (normalized autocorrelation at least 0.5 for 80–400 Hz) among the last five loud ones. Keyboard clicks and taps have no pitch (none of 25 Enter-click blocks reached 0.5; 44% of the operator's voice blocks did), so they neither start nor end a recording. The endpointer only decides when to stop: the **whole recording** goes to recognition, including when no voiced start was found.
   - Capture uses **WASAPI exclusive mode** on the default microphone (48 kHz). That is the raw signal: Windows voice processing is bypassed, so its noise gate cannot cut the start of a word.
   - The stream is read through a **callback**. Blocking reads in exclusive mode silently dropped about a third of the samples (see November 16).
   - Downsampling to 16 kHz low-passes first, so the raw stream's 8–24 kHz noise does not fold into the speech band.
   - If exclusive mode is not available, the recorder uses the shared device and warns when its input is gated.
3. **Vosk keyword recognition** runs offline in grammar mode, with a small English and a small Chinese model (about 40 MB each). Each model can only output the vocabulary words it knows or `[unk]`, so a short word is chosen among the targets instead of being transcribed freely. Words at confidence 0.5 or more from either model are kept. Both models together take about 0.1 s.
4. The recognized words are matched against `configs/voice_targets.json`: words and synonyms per detector label (`cup`, `bottle`, `handbag`), in English and Chinese.
   - English matches whole words with plurals, plus near misspellings when typed.
   - Words of two labels in one utterance count as ambiguous, unless the two language models disagree and one label's summed confidence is at least 0.25 ahead.
   - Traditional forms and homophones in the file only matter for typed text; the grammars use the words each model knows.
5. The flight prints what each model heard, with confidences, and which label that is. It asks up to three times. With no target it ends as `no_target` and does not take off. With a target it retargets the detector and planner and takes off.

Each attempt is logged as a `voice` row in `flight.jsonl`: recognized words per language, capture path, noise floor and gating, whether a voice was detected (`heard`), seconds recorded against seconds elapsed (`captured_s`, `wall_s`; the recorder warns when audio went missing), and result. Every spoken attempt's whole recording is saved as `voice-N.wav`.

The Chinese words in the vocabulary file are stored as JSON `\u` escapes, because the repository check keeps tracked files ASCII. `python -m objectpilot.voice words` prints them decoded.

Setup, while the laptop still has internet (on the aircraft's Wi-Fi it has none). The models go to `models/vosk/`, which Git ignores like the YOLO weights.

```bash
python -m pip install -e '.[voice]'
python -m objectpilot.voice download
python -m objectpilot.voice devices
python -m objectpilot.voice listen
python -m objectpilot.step_approach fly --listen --weights models/yolo11s.pt --height-cm 157 --out runs/approach-voice-07
```

- `voice devices` lists the microphones and the capture path the recorder will use.
- `voice listen` is a microphone test without the aircraft.
- `voice file clip.wav` recognizes a saved clip.
- `voice parse "find the bottle"` checks the matching alone.

### Why not Whisper (November 15)

The first version transcribed freely with faster-whisper (`base`). In flights `approach-voice-03` and `-04` the operator said "cup" and once Chinese "cup" twice. It reached no target:
- **Transcripts:** `''`, `Up!`, `Mark.`, `Up!`, `Up.`, and `bag, <Chinese cup>`, which counted as ambiguous.
- **What the clips show:** each saved clip had 85–100% exact-zero samples around the word, against 0.3% in exclusive mode. Windows noise suppression on the Intel microphone array was gating the input, probably reacting to the drone's fan. A gate that opens on loudness drops the quiet /k/, which leaves "up".
- **Whisper `small` could not recover it either:** `Hot`, `Hop`, `Pop`. Free transcription is weakest on isolated short words.

Same six clips plus eight Windows text-to-speech clips (Zira, English; Huihui, Mandarin):

| Recognizer | November 15 microphone clips | Synthesized clips | Time per command |
|---|---|---|---|
| faster-whisper `base` (first version) | 1 of 6 | 8 of 8 | about 2.2 s |
| faster-whisper `small` | 1 of 6 | 8 of 8 | 3–7 s |
| **Vosk grammar, English + Chinese** | **6 of 6** | **8 of 8** | **about 0.1 s** |

The Vosk results for the six recorded clips: `cup` five times (confidence 0.65–1.0), once `mug` (0.79, also cup), and the Chinese word from the Chinese model (0.93–1.0). The synthesized set includes a sentence with no target, which both versions refused. The same clips also pass when fed through the 48 kHz raw-capture path at a tenth of their level. The new capture path itself has not been tried with a real voice yet.

## November 16: the raw capture dropped a third of its samples

Flight `approach-voice-06` (battery 87%) **arrived** 80 s after takeoff with 22 planner commands, after two search turns. One 26 cm strafe timed out and was sent again. The target came from typing: both spoken attempts failed.
- **Attempt 1:** "no voiced speech heard". 11 loud blocks were rejected as clicks; no block had a pitch.
- **Attempt 2:** 28 loud blocks were rejected. Speech started on two pitched blocks of low room hum after the word; the saved clip holds only the word's last 0.3 s, and neither model heard anything.

Cause, found before changing anything:
1. **The operator's voice reached the recorder without pitch.** In the saved clip the word is a smeared band below 1.5 kHz without harmonics, voicing 0.1–0.4. The same voice in the shared-mode clips of November 15 shows clear harmonics.
2. **The raw stream lost samples.** Every exclusive-mode clip (`approach-voice-05` and `-06`) has its largest sample-to-sample jump exactly at the 30 ms read boundary, 5–8 times the median; the six shared-mode clips have none. Live on the laptop, 2 s of blocking reads returned 1.32 s of audio (6 s: 3.96 s) with no overflow flag. The same device read through a callback returned 1.98 s (6 s: 6.0 s) and no boundary jump. Speech cut into pieces every few milliseconds has no pitch, so the November 15 endpointer filed it with the clicks.
3. **The endpointer threw the audio away.** It returned only what came after a voiced start, so a missed start lost the word for good. My November 15 tests fed audio files to the endpointer and never used the live stream.

Fixes: callback capture, the whole recording to recognition, low-pass before downsampling, the `heard`/`captured_s`/`wall_s` log fields, and a stop 1 s after speech once speech started (it had required a third pitched block, and a clipped "cup" can have only two).

Check on the operator's six November 15 clips (shared mode, intact), scaled to raw-microphone level and fed as a 48 kHz stream of raw room noise from the live callback capture, the real Enter click from `approach-voice-05`, then the word 0.9 s or 2.9 s later:
- 11 of 12 recognized as cup; the miss is a short unclear clip at one delay, recognized at the other
- every short word ended the recording about 1.5 s after it
- before the stop fix, two late words were never marked as started and ran to the 6 s limit; whole-recording recognition still got both

A test word played through the laptop speakers did not reach the microphone (speakers silent).

Flight `approach-voice-07` (battery 90%), the same afternoon with the new recorder: **the spoken target worked and the flight arrived.**
- Attempt 1 recorded 1.80 s in 1.81 s, so nothing was lost, but it held no word. A quiet pitched sound, about a seventh of the word's level, counted as speech; 1 s of quiet after it ended the recording before the operator spoke. Both models correctly returned nothing.
- Attempt 2: `cup` at confidence 1.0 from the English model. The clip shows the word with clear harmonics.
- The planner searched 11 turns (about 350°), found the cup and arrived 127 s after takeoff: 32 commands, no errors.

## November 15, evening: voice and a 2.5 m search

Three more flights failed:

| Flight | Start | What happened | Cause |
|---|---|---|---|
| `approach-voice-05` | `--listen`, raw capture | Three attempts, nothing recognized. Both models returned no word at all, not even `[unk]`. | Each saved clip is one 0.15–0.25 s broadband burst with no pitch: the Enter key, which the raw microphone now hears. The recorder took it as speech and stopped 0.8 s later, about 1.4 s after Enter, before the word was spoken. Windows noise suppression had removed such clicks before. My earlier check used clean speech and Gaussian noise, so it never contained one. |
| `approach-2026-11-14/06`, `07` | 2.5 m, facing away, cup among distractor prints, `--class-name cup` | 12 search turns over 360° without one cup detection at the 0.25 threshold; 06 stopped by Ctrl+C, 07 `not_found`. | The cup print was in view at two headings (frames saved). At that distance it is about 50 px wide in the 960×720 stream, and YOLO11s scores it erratically. At imgsz 960 (the setting since November 13) it scored 0.04–0.07; at 1280 it scored 0.23–0.66; on 2/3 crops at 640 it scored a median of 0.37, seen in 5 of 6 frames. In run 06 the drone stood farther away and no setting scored it above 0.19. |

Fixes:
1. **Voice:** endpointing starts on voiced sound only (step 2 above). Tested on composites of the real click and raw room noise from `approach-voice-05`, followed by spoken words at raw-microphone level:
   - all four were captured from the word, not the click, and recognized
   - the click-only clips recorded nothing
   - the five earlier spoken clips are all recognized, including the 4 s clip with a pause before the second word
2. **Detection:** while the target is unseen or small (box under 20% of the frame height), each frame is searched on the full frame and on four overlapping 2/3 crops at 640 (`objectpilot.vision.detect_tiled`). Otherwise the full frame alone is searched at 640. Replaying the saved search frames:
   - run 07 gets the cup at −67° (0.29, 4 of 6 frames) and −35° (0.38, 5 of 6), where 960 had nothing
   - the earlier finds score 0.82–0.89 instead of 0.63–0.89
   - none of the 41 search headings in five flights produced a false cup (people, chairs, backpack and bottle prints)
   - run 06 still finds nothing
   - cost: about 0.25 s per frame with crops, 0.06 s without
3. **Planner:** a centered search candidate that is small (box height under 0.26) and below the 0.45 confirmation gets up to two 40 cm forward steps toward it before the two confirming looks (`candidate_approach`). Detector confidence rises as the print grows: about 0.3 at 2.5 m, 0.8–0.9 at 1.8 m.

The pretrained detector's range for this cup print in the live stream is about 2.5 m. Beyond that a detector trained on TT frames of the prints is needed; the flight logs now hold several hundred such frames.

## Flights on November 15, 2026

Log folder `runs/approach-2026-11-14`. Cup print with distractor prints; start 1.8 m out, facing away so the print was out of view. Changed planner, stand-off 0.50 m, flight height 157 cm.

| Flight | Battery at takeoff | Result |
|---|---|---|
| 01 | 45% | Searched four 30° turns. Then the battery read 32%, the aircraft started descending by itself (vertical speed −6 dm/s) and answered the next turn with `error Not joystick`. At 12 cm the flight layer reported `height_out_of_bounds` and sent `land`. Now reported as `aircraft_descending_on_its_own`. |
| 02 | 7% | Stopped at pre-flight. |
| 03 | 69% | **Arrived** in 49 s, 14 commands: two search turns, face, sweep, one centering strafe, two final steps. ToF 0.54 m. |
| 04 | 45% | **Arrived** in 53 s, 15 commands, one centering strafe. ToF 0.46 m; battery 28% at landing. |
| 05 | 26% | Stopped at pre-flight. |

The over-correction of November 13 is gone: one centering strafe per arrival, against ten in the 30° flight. Battery: 45% at takeoff led once to a self-landing after 18 s and once to an arrival at 28%. Takeoff at 60% or more leaves margin.

## Flights on November 13, 2026

Cup print center at 148 cm, flight height 160 cm, stand-off 0.65 m, the planner as first written.

| Flight | Start | Result |
|---|---|---|
| 1 | 1.5 m straight in front, facing the print | Takeoff refused: `error, high temp`. The script then sent `land` five times and warned that landing was not confirmed; fixed (see Safety layers). |
| 1, repeat | Same | **Arrived** in 38 s, 13 planner commands: face, sweep, one 38 cm strafe, one forward step, verify, 0.66 m. |
| 2 | 1.8 m from the print, 30° off its normal | **Arrived** in 76 s, 25 commands, 17 of them centering and distance corrections (see [STEPWISE.md](STEPWISE.md)). |
| 3 | 1.8 m in front, turned away; other prints on the wall as distractors | Found the cup after two `cw 40` turns and squared up; landed at 25% battery during the verify refit (51% at takeoff). |
| 3, repeat | Same; three backpack prints beside the cup and a person in view | 9 × `cw 40` covered 360° (state yaw 0, 38, 77, …, −14), then `not_found`. |

Three more attempts stopped at pre-flight on the old 50% battery threshold (40%, 17% and 45%), and one with no SDK reply.

**Why the last search missed.** The saved frames show the cup print sharp and complete at yaw 77° (at the right edge, cx 0.83) and at 115° (left edge, cx 0.13). It sat about halfway between two 40° views. These are not motion-blurred or stale frames: every observation's six frames match each other. YOLO11s found it in each frame, but below the 0.45 threshold:

| Frame | Detected at 640 px (as flown) | Detected at 960 px |
|---|---|---|
| yaw 77°, cup at the right edge | 0.43, 0.16 | 0.36, 0.39 |
| yaw 115°, cup at the left edge | 0.19, 0.20 | 0.60, 0.54 |

SDK rotations have a fixed rate. Every observation happens after the turn has stopped, so a slower turn would not have changed the frames. Changes:
- 30° search steps, so the print is within 15° of some view's center.
- Inference at the 960 px stream width.
- A 0.25 detector threshold. A box below 0.45 is a candidate: the planner turns it to the image center and requires 0.45 within two looks. Otherwise it skips that bearing and searches on.

## Simulation through the full flight loop

`simulate` runs `ApproachFlight` against the geometric test world from the `stepsim.scenario` starts: 1.5–3.2 m away, up to 50° off the print's normal, 40% facing a random direction. It runs the same code as `fly`, including takeoff, climb, the flight-layer guards and landing. It is scored with the same rule as stepsim: arrival with the true stand-off within 8 cm, offset within 8 cm, heading within 8°, and never inside the minimum. Seeds 60000–60299, stand-off 0.50 m, height 154 cm:

| Noise | Success | 0–15° / 15–30° / 30–50° | Heading error (median) | Offset (median) | Commands | Closest to wall |
|---|---|---|---|---|---|---|
| Default (assumed) | 98.0% | 100 / 99.0 / 95.2% | 1.7° | 2.3 cm | 20 | 0.42 m |
| Flight-measured | 96.3% | 96.7 / 99.0 / 93.3% | 1.5° | 2.5 cm | 25 | 0.41 m |

With the flight-measured noise, the planner as flown on November 13 reaches 71.0% here, with a median of 19 centering and distance corrections; the changed planner needs 7. Remaining failures with that noise: five `not_found` (starts beyond 3 m, where YOLO11s cannot detect the print, or 45–50° off the normal, where the assumed detection falloff applies) five arrivals 8.1–9.2 cm off center, and one that stopped at 0.42 m. Simulated time is not flight time: a simulated observation takes 0.6 s, a real one about 1 s.

## Limitations

- The changed planner has flown twice (one start, one room). Oblique starts have not flown with it.
- The spoken target has worked in one flight, one operator, one room, before takeoff (no propeller noise). A quiet pitched sound before the word can end a recording early; the operator then repeats (`approach-voice-07`, attempt 1).
- Pretrained YOLO11s finds the cup print to about 2.5 m in the live stream (with crops); farther starts need a fine-tuned detector.
- Detection confidence is not modeled in the test world (every simulated detection scores 0.9), so the candidate search is covered by unit tests and the flight frames only.
- Detection against viewing angle is assumed (falling from 35° to 65°). Measure it on the stand before trusting oblique starts.
- Only the cup print is measured. The bottle and third prints, and their sizes, are unscreened.
- Free height has arrived once (December 3, one print height, one start). Its range estimate beyond ToF range (0.246 / box height) is the cup print's; another print or a real object needs its own value.

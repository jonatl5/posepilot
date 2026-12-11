# Continuous tracking after the arrival

Status, December 9, 2026: flown on December 3 (`runs/track-02`) with the first version of the tracker, twice on December 7 (`runs/track-04`, `runs/track-05`) with the changed one, and on December 9 (`runs/track-06`) with the heading of the wall normal held: 0.8° off it in the median. In that flight the approach took 23 commands, 10 of them to reach 0.50 m, which tracking leaves at once; the approach of a tracking flight now ends near the tracking distance (simulated, not flown; see [The December 9 flight](#the-december-9-flight)). Since the same day the probe runs only with `--probe`: tracking starts at the arrival with the response of this aircraft's three probes (simulated, not flown). In `runs/track-05` the aircraft tracked 9° off the wall normal, and a jump of the height reading drove the up/down command to its cap. Both were changed the same day: tracking now keeps the heading of the wall normal that the approach found, and a jump of the height reading is taken as the floor. The heading change flew on December 9; the height change met no large jump there. The rest of the `track-05` log is not analysed. On December 7 the commands reversed 0.1 to 0.3 times a second, the range estimate stayed within 0.88–0.96 m and the aircraft did not turn away after a loss; commands of 5 units or less moved the aircraft far less than the model assumes, which is open (see [The December 7 flight](#the-december-7-flight)). On December 3 the approach arrived, the probe ran, the aircraft tracked for 30 s and landed normally. The target stayed in view, but the commands reversed about 1.7 times a second and four things went wrong (see [The December 3 flight](#the-december-3-flight)). The tracker was changed for what that flight showed and uses the response measured in it. The simulation results below are those of the tracker after the December 7 changes.

`objectpilot.track_flight` flies the approach of [STEP_APPROACH.md](STEP_APPROACH.md) with its arrival changed: it ends 0.6 to 1.0 m from the wall instead of at 0.50 m within 5 cm, and the target may be 10 cm off the optical axis and 10 cm off the arrival height, instead of 4 and 5 cm (see [The December 7 flight](#the-december-7-flight) and [The December 9 flight](#the-december-9-flight)). When the planner reports `arrived`, the aircraft no longer lands: it follows the target at 0.9 m while it moves, after one step back if it arrived inside 0.8 m. There is no hover-and-decide loop in this part. A control tick every 50 ms sends one `rc` command; the detector runs on the newest frame in its own thread; the forward ToF is polled in a third.

| File | Role |
|---|---|
| `objectpilot/track.py` | `TrackController` (estimate, predict, command, limits) and `Probe`. No I/O. |
| `objectpilot/tracksim.py` | Test world for the controller: an `rc` response with delay, lag and dead band, video and detector delay, noise, dropouts, a second box around the print, a moving target. |
| `objectpilot/track_flight.py` | The flight: approach, back-off, probe (on request), tracking loop, `rc` allowlist, logs, `simulate` and `summary`. |

## How it follows

**Frame.** Everything is kept in a frame fixed where tracking begins: n along the wall normal that the approach found with its ToF sweep, l to the right, z up. `track_flight` hands the controller the state yaw at which the aircraft faces that normal: the yaw at the arrival, corrected by what the planner still had to turn. The aircraft's own place in that frame is modelled from the commands it was sent and from the state-stream yaw; its height is described under **Height** below. The model is the response measured on December 3: the aircraft does nothing for 0.25 s after a command and then follows it with a lag of 0.45 s.

**Estimate.** A detection gives the target's place relative to the lens: depth from the box height (box height × range is constant; the constant is taken from the arrival hover, where the forward ToF gives the range), sideways and vertical offset from the box center. A frame is old when it reaches the detector, and the aircraft has moved and turned since. So the offset is added to where the aircraft was `latency_s` (0.20 s, from the flight) before the frame arrived, read from a short history. The result is the target's place in the fixed frame, which does not change when the aircraft moves. One alpha-beta filter per coordinate keeps position and velocity; the velocity is the target's own motion.

Two corrections to the box:

- **Which box.** YOLO11s sometimes boxes the whole sheet around the cup print as a second cup, 1.8 times as tall. Of two boxes one around the other, the inner one is taken. A box is the target only if it is within 0.30 of the frame from the last one and its height is within a factor of 1.25 of the last one; the factor widens by 0.4 for every second without the target.
- **Flat print.** The target is an upright flat print and the camera looks down 11.5°. High in the image the print is seen square on and its box is taller; low in the image it is seen from above and its box is shorter. Uncorrected, the range from the box height changes by 10% between the two. `flat_factor` removes this. For a target that is not flat, set `flat_target=False`.

A box cut by the top or bottom edge of the image says nothing about the range: the estimate along n stands still for it.

**Predict and command.** A command sent now has most of its effect 0.7 s later (delay plus lag). Each tick therefore

1. extrapolates the target to that moment,
2. works out where the aircraft will come to rest from the commands it has already been sent,
3. commands

        velocity = gain × (where the aircraft should be − where it will be) + feed_forward × target velocity

Step 2 keeps the controller from answering one error many times before its first answer shows. Without it the aircraft swings past a target that stops. `feed_forward` is 0.5; with 0 and without steps 1 and 2 this is the purely reactive controller of the comparison below.

**Where it should be** (`--track-follow`):

- `strafe` (default): 0.9 m in front of the target along n. The aircraft slides sideways with the target and keeps the heading of n, square to the wall. It leaves that heading only as far as keeps the target within 12° of the image center line while it catches up (`view_deg`), and turns back. Until December 7 the yaw pointed the camera at the target and n was the heading after the probe; `square=False` is that behaviour.
- `yaw`: 0.9 m from the target on the line of sight. The aircraft turns to face the target and moves only forward and back. For a target that slides along a wall this ends oblique to the wall and close to it, and the forward ToF does not see a wall it approaches at an angle. Use it only away from walls.

Up/down keeps the target at the image height it had in the first five boxes of the tracking, at most 10° from the image center. It does not move the target to the image center: the approach arrives with the target above the center, and centering it means a climb toward the ceiling.

**Height.** The state-stream height is the distance to whatever is under the aircraft, not the height above the floor it took off from. The controller's own height is the climb it commanded (through the same delay and lag as the other channels), pulled toward the reading at no more than 0.10 m/s. When the reading is more than 8 cm off, the difference is taken as a change of the floor and the height goes on from the model; the row field `floor` holds the sum taken off. A step of the reading therefore moves neither the estimate of the target's height nor the up/down command. Until December 7 the reading was the height.

**Lost target.** For 0.6 s the command follows the prediction. Then the aircraft stops translating. If the last box was more than a quarter of the frame from the image center line, or the predicted target more than 15° off the heading, the aircraft turns that way for 2.5 s at 25°/s. Otherwise it holds still (`hold`): a target that was lost in the middle of the image has not gone anywhere. Then it hovers. After 8 s without the target the flight ends as `target_lost` and lands.

## The rc probe

**Since December 9 the probe runs only with `--probe`.** It takes 26 s of every flight, and the three probes of this aircraft agree:

| Flight | Forward/back | Left/right | Up/down | Yaw |
|---|---|---|---|---|
| `track-04`, December 7 | 1.23 cm/s | 1.24 cm/s | 0.57 cm/s | 0.58°/s |
| `track-05`, December 7 | 1.33 cm/s | 1.22 cm/s | 0.56 cm/s | 0.42°/s |
| `track-06`, December 9 | 1.16 cm/s | 1.33 cm/s | 0.78 cm/s | 0.44°/s |
| Used without the probe | 1.225 cm/s | 1.242 cm/s | 0.574 cm/s | 0.5°/s |

All per unit. Without `--probe`, `fly` uses the medians of the three (`FLOWN_RESPONSE` in `objectpilot/track_flight.py`) and reduces the caps as a probe with those values would: 25 forward, 28 back, 24 sideways, 34 up and down, 60 yaw. Yaw keeps 0.5°/s: the probe's first yaw pulse turns less than its second in every flight, so its mean reads low, and a steady turn on December 3 gave 0.5. The line `rc probe skipped: ...` in the log holds the values used. What is given up: the check of the signs and of a response that is too strong, before every tracking. For another aircraft, new propellers or firmware, or after a crash, fly once with `--probe`.

With `--probe`, before tracking and with the target still, the aircraft sends zero `rc` for 1 s and then makes eight small moves: 20 units (up/down 30) for 0.9 s, then 1.8 s of zero, in this order: yaw clockwise and back, backward and forward, up and down, right and left. After the two yaw pulses, and again at the end, it turns back to the heading of the wall normal by the state yaw, with 6 to 20 units until the yaw has read within 1.5° for 0.6 s (8 s at most; `rc probe: heading not restored` otherwise). The two yaw pulses do not cancel: in all three flights the first turned less than the second and left the aircraft 3°, 5° and 9° off. That is about 26 s in all. With the response of the December 3 flight each move is about 9°, 20 cm forward or back, 14 cm up or down, 18 cm sideways.

| Channel | Measured by |
|---|---|
| yaw | state-stream yaw |
| forward/back | forward ToF; the box height where a pulse leaves the ToF's 1.2 m |
| up/down | state-stream height |
| left/right | sideways offset of the target in the image |

Every reading is the median of the last 0.35 s.

- A channel that moves against its command ends the flight: `rc_sign_mismatch: <channel>`.
- A pulse that moves more than three times the configured amount ends the flight at once: `rc_response_too_strong: <channel>`. The backward pulse comes before the forward one.
- A measured value between 0.3 and 3 times the configured one replaces it in the controller. A channel that answers more strongly gets its cap reduced by the same factor, so the fastest commanded speed stays what the caps mean: 0.31 m/s forward, 0.35 m/s backward, 0.30 m/s sideways, 0.20 m/s up and down, 30°/s.
- A channel keeps the configured value if it could not be measured (target unseen, ToF out of range), if one of its two pulses is not positive or more than five times the other, and, for left/right, if the target moved more than 10 cm sideways within one pulse of another channel. The log says which: `rc probe: left/right not measured: the target moved during the probe`.

In the test world the probe reads forward/back, up/down and left/right within 2% in the median of 12 starts (single starts 0.77 to 1.24 times the true value) and yaw 22–33% low. Yaw reads low because it is the first channel and the world, like the aircraft, answers its first pulse late: the flights' yaw samples were 0.44 and 0.72, and 0.17 and 0.67°/s per unit. A value also reads low when the aircraft has not finished moving at the end of the 1.8 s.

The probe does not measure the delay and the lag of the response or the video delay. Those are the values read from the December 3 log. It sends one command size per channel, so it cannot tell a dead band from a lower speed per unit; the December 7 flight shows that small commands answer much more weakly than the probe's.

## Safety layers

These come on top of the approach's layers in [STEP_APPROACH.md](STEP_APPROACH.md), which stay in force until the arrival.

| Layer | Rule |
|---|---|
| Allowlist | `rc a b c d` only with integers within ±40 (yaw ±60). Every other flight in the package still refuses `rc`. |
| Sender | A thread repeats the newest command every 50 ms. A command older than 0.35 s is replaced by zeros, so a stalled control loop stops the aircraft. Zeros are sent four times when tracking ends, before `stop` and `land`. |
| Controller | Caps 28/32/30/40/60 units (forward/back/sideways/vertical/yaw); slew limit; forward speed falls to zero at 0.50 m of clearance (forward ToF or estimated range, whichever is shorter) and reverses inside it, faster the deeper inside; vertical speed falls to zero at the planner's height limits, upward by the higher and downward by the lower of the height reading and the controller's own height; a box that reads farther than 2.5 m is not followed; the box rules above. |
| Leash | The modelled travel from the tracking start is limited to 1.5 m: beyond it the command has no outward part and pulls back in. Only the clearance rule may override it. |
| Flight layer | Ends tracking and lands on: forward ToF under 0.30 m for 0.5 s (`too_close`), state packet older than 1.5 s, battery under 25%, height outside the plan's limits, the target lost for 8 s, a video or detector error, the tracking time (`--track-seconds`, default 60) and Ctrl+C. |

What these layers do not cover:

- **Nothing senses an obstacle beside or behind the aircraft.** Sideways only the leash and the speed cap limit it, and the leash is on the modelled position, which is as good as the speed per unit (left/right: 1.2 cm/s per unit in both December 7 probes) and counts commands of 5 units or less that barely move the aircraft.
- **Nothing senses what is under the aircraft except the height reading.** Over something on the floor the reading falls by its height; the flight layer lands when the reading leaves the plan's limits. Keep the floor clear where the aircraft can go.
- **If this program or the Wi-Fi link dies while a non-zero `rc` is in effect**, the aircraft keeps flying that command until it lands by itself 15 s after its last command: up to about 6 m at the allowlist's limit. Keep the room clear to that distance, or lower `--track-speed`.
- The forward ToF answers for whatever is on the optical axis. For a small hand-held target that can be the person or the wall behind it.
- After a loss of more than 1 s the controller takes the most confident box of the target class again, wherever it is in the frame, if its height fits.

## The December 3 flight

`runs/track-02`, first version of the tracker, cup print held by hand against a grey wall. `runs/track-01` ended `no_sdk_mode` before takeoff. Outcome `tracked`: 16 s of probe, 30 s of tracking, normal landing. The box center stayed between 0.39 and 0.65 of the frame width for 90% of the detections. All four channels moved in the commanded direction.

Read from the log (one flight):

| Quantity | Assumed before | December 3 |
|---|---|---|
| Forward/back per unit | 1 cm/s | 1.1 cm/s |
| Yaw per unit | 1°/s | 0.5°/s in a steady 25-unit turn |
| Up/down per unit | 1 cm/s | 0.35–0.55 cm/s |
| Left/right per unit | 1 cm/s | not measured: the print was moved about 36 cm during the probe (samples 0.46 and 1.2 cm/s) |
| Command to motion | delay 0.08 s, lag 0.30 s | about 0.7 s in all; in the model 0.25 s delay and 0.45 s lag |
| Video delay against the state yaw | 0.30 s | 0.20–0.25 s |
| Control loop | 50 ms | 50 ms ticks, 16.7 detections per second, state 0.05 s old |

The first `rc` pulse after the SDK `back` step (yaw +20 for 0.7 s) did nothing; the second (−20) turned the aircraft 3°.

What went wrong, and what was changed:

| Seen in the flight | Cause | Change |
|---|---|---|
| Left/right and yaw commands reversed about 1.7 times a second | The model of the aircraft's own motion was twice too fast in yaw and had no delay. The difference appeared as motion of the target and was fed forward. | Measured speeds, delay and lag in the model; the command counts what was already sent; smoother filters, lower gains. |
| Range read 0.2–0.5 m at 0.9 m, 25 times; the aircraft backed away at 31 units | The sheet around the print was boxed as a cup (box height 0.44 against 0.24, confidence 0.3–0.7) and taken. | Box choice by nesting and height. Replaying the log through the changed controller rejects all 25. |
| After 0.6 s without a detection of a still, centered target the aircraft turned 24° away | The turn after a loss followed a velocity that was not real. | Turn only if the target was near a side edge; otherwise hold. |
| Climb from 167 to 193 cm (limit 190) | The controller centered the target, which was at 0.29 of the image height at the arrival. | The arrival framing is held. |
| Tracking began with the target out of view | The print had been moved during the probe. | The probe waits 1 s first, notes a target that moved, and a beep marks the start of tracking. |

Replay of the logged boxes and state through both controllers, with the logged commands as what was sent: the estimated target speed (95th percentile) falls from 0.57 to 0.14 m/s along n, from 0.28 to 0.18 m/s sideways and from 0.23 to 0.13 m/s vertically. The target was held by hand, so its true speed is not known; the replay shows only that the estimate is steadier on the same data. It cannot show how the aircraft would have flown.

## The December 7 flight

`runs/track-04`, the changed tracker. `runs/track-03` was stopped with Ctrl+C before takeoff. Outcome `tracked`: 23 s of probe, 30 s of tracking, normal landing. The probe measured all four channels: yaw 0.58°/s, forward/back 1.2 cm/s, up/down 0.57 cm/s and, for the first time, left/right 1.2 cm/s per unit.

The approach took 92 s from the first observation to `arrived`, against 44 s on December 3:

| Part | Time | What happened |
|---|---|---|
| Facing, first step forward, level | 26.5 s | 5 commands. Beyond the forward ToF's range an observation takes 4.7 s instead of 1 s (four of them). The height was 9 cm off: `down 20`, which put the target out of view, then `up 29`. |
| Sweep for the wall normal | 11 s | 5 turns. |
| Distance | 14.5 s | `forward 36` moved 40 cm and ended at 0.445 m (stand-off 0.5 m); two steps back to 0.755 m, the clearance for a strafe. |
| Sideways centering | 35.5 s | 12 strafes in 6 pairs; December 3 needed 3 commands. |
| Last step and hold | 4 s | `forward 33` to 0.499 m. |

The centering did not converge because the error was about 6 cm, less than the SDK's smallest step of 20 cm. The planner makes such a correction as a longer step and a 20 cm step back, for example `right 28`, `left 20`. In this flight every 20 cm strafe travelled 15–17 cm (five of five) while the steps of 26–31 cm travelled their full length. Each pair therefore moved about 13 cm instead of 8 and left the target 5–9 cm on the other side, outside the 4 cm tolerance (6 cm after three corrections). One `left 30` put the target out of view. The sixth pair happened to end 4.5 cm off.

Change: for tracking flights the sideways tolerance at the arrival is 10 cm (`APPROACH_LATERAL_TOL_M` in `objectpilot/track_flight.py`). Tracking backs off to 0.9 m and centers the target itself. The approach flown alone keeps 4 cm, and the planner's assumption that both steps of a pair fall short alike is not corrected here. At 10 cm the forward ToF points at the edge of a 19 cm print: on a wall it reads the wall at the same distance, but for a target with nothing behind it the reading may miss the target.

### Tracking on December 7

The print was held by hand against the wall and moved to the right, up beyond the height limit, to the left, and in the last 9 s slowly down. 587 ticks in 30.0 s: 576 in `track`, 11 in `hold`, none in `turn` or `hover`.

| Quantity | December 3 | December 7 |
|---|---|---|
| Command RMS, left/right, forward/back, up/down, yaw (units) | 16.4, 15.4, 12.0, 17.3 | 7.6, 3.2, 8.5, 6.8 |
| Largest command (units) | 30, 31, 30, 47 | 24, 11, 28, 22 |
| Reversals a second above 5 units, same order | 1.57, 0.57, 1.10, 1.63 | 0.13, 0.00, 0.23, 0.30 |
| Estimated range | 0.62–1.55 m | 0.88–0.96 m (forward ToF 0.88–1.02 m) |
| Estimated target speed, 95th percentile, n, sideways, vertical | 0.68, 0.33, 0.24 m/s | 0.06, 0.15, 0.12 m/s |
| Box center across the frame, 5%, median, 95% | 0.39–0.65 (5% and 95%) | 0.41, 0.54, 0.66 |
| Longest time without a box | 2.6 s; 39 ticks in `turn`, one turn of 24° away from a still target | 1.1 s, in `hold` |
| Detector results a second | 20.3 | 10.2 |

What the target did and how the aircraft answered (times from the start of tracking):

- 7–9 s, to the right. The box went to 0.68 of the frame width at 8.0 s, about 16 cm off the axis at 0.96 m. The aircraft strafed at up to 24 units, had the box at the middle again at 9.6 s and passed it to 0.47.
- 11–14 s, up. The box center rose from 0.44 to 0.12 of the frame height in 1.1 s, about 24 cm. The aircraft climbed from 181 to 187 cm; the height limit is 190 cm, so it could not follow further. The box was cut by the top edge. The range estimate did not jump, and during 1.0 s without a box the aircraft held instead of turning. The print came back down at 15 s.
- 15–19 s, to the left and back: followed, box between 0.35 and 0.67 of the width.
- 21–30 s, slowly down. The height fell from 179 to 151 cm (3 cm/s) while the box stayed at 0.43–0.50 of the frame height against 0.39–0.40 at the start: the aircraft followed about 4 cm behind. The saved frames show the arm that holds the print go from reaching up to level.

Open after this flight:

1. **Small commands do far less than the model assumes.** The controller's model of its own motion is proportional: speed per unit times the command. In the last 9 s the mean commands were +3.3 left/right, +2.1 forward, −9.8 up/down and +2.7 yaw. The model made of them a turn of 14°, 0.19 m forward and 50 cm down; the state showed 2°, the ToF 4 cm farther, and the height 28 cm down. Up/down by command size, over one-second windows of both flights: under 5 units no motion, 5–9 units 0.15–0.32 cm/s per unit, 9–14 units 0.31–0.46, and the probe's 30 units 0.57. In this flight 60% of the left/right ticks, 78% of the forward/back ticks and 62% of the yaw ticks carried 1–5 units. Two effects. The last few centimetres and degrees are never corrected: the box center stayed at 0.54 and the range at 0.92–0.94 m against 0.90 m. And the modelled travel grows without the aircraft moving: it reached 0.67 m here, and the leash stops outward motion at 1.5 m of this modelled travel, so a tracking time of a minute or more could reach it falsely. The test world has a dead band of 2 units (6 in one of the other worlds); the controller's model has none. Not changed yet.
2. **The detector ran at half its December 3 rate**, in the probe as well as in tracking (9.8 and 10.2 results a second against 23.0 and 20.3), and the newest box was 0.17 s old in the median against 0.08 s. The approach shows the same: an observation beyond the ToF's range took 4.4–4.8 s against 2.4–2.6 s. The tick stayed at 50 ms. The log does not record the detector's time per frame, so the cause is not known; it lies in the computer, not in the tracker (the same weights and image sizes were used).
3. 282 of the 307 detector results gave a box that was taken. The log does not say why the other 25 did not.

One flight, target moved by hand: its true motion is not known, so the distances behind it are read from the image, not measured.

### The second flight of December 7 (`runs/track-05`)

Flown with the 10 cm arrival tolerance: `arrived` after 11 commands, 65.7 s into the log (December 7, first flight: 128.1 s), no sideways centering. Outcome `tracked`, 30.0 s, 496 ticks in `track` and 89 in `hold`. Only two things have been read from this log so far. Both are changed (below), simulated and not flown.

1. **The aircraft tracked at an angle to the wall.** The approach ends facing the wall normal found by the ToF sweep. The probe's two yaw pulses do not cancel: the first turns less than the second in every flight so far.

   | Flight | State yaw at the arrival | After the probe | Median while tracking (lowest to highest) |
   |---|---|---|---|
   | `track-02` | −7° | −10° | −10° (−19° to 12°) |
   | `track-04` | 136° | 131° | 130° (121° to 135°) |
   | `track-05` | −16° | −25° | −25° (−40° to −7°) |

   The controller's frame (n, l) is the heading at its first tick, after the probe, and `follow="strafe"` puts the aircraft in front of the target along that n. In `track-05` that line was 9° off the wall normal, and nothing in the controller refers to the normal. The yaw command only points the camera at the target.
2. **The height reading jumped, and the up/down command followed it.** While the aircraft strafed to the right at 24 units the state height fell from 171 to 88 cm in 2.3 s, by up to 60 cm in a quarter of a second (the other flights: 3–5 cm), and it did so again near the end (111, 69, 129 cm within 0.8 s). The aircraft cannot move that fast, so something stood under it. The target's height is the aircraft's height plus what the image shows, so the estimate went from 1.67 m to between −0.22 and 2.32 m, and the up/down command stayed at its cap of 35 units, in either direction, for seconds at a time.

Changes:

| Seen in the flight | Cause | Change |
|---|---|---|
| Tracking 9° off the wall normal | The frame was the heading after the probe; the yaw only centered the target. | The frame is the wall normal of the approach. In `strafe` the heading of the normal is held and left only to keep the target within 12° of the center line. The probe turns back to that heading after its yaw pulses and at its end. |
| Up/down at its cap after the height reading jumped | The reading was taken as the aircraft's height. | The height is the modelled climb, corrected by the reading at 0.10 m/s at most; a reading more than 8 cm off is the floor. Both heights limit the climb. |
| (test world only) one flight in 100 ended `rc_sign_mismatch: move` | Before tracking, a frame with only the sheet boxed read 0.7 m at 1.3 m; the probe's backward pulse had left the ToF's range and was measured by the box height. | Before tracking a box must also be within a factor of 1.25 of the height of the last one taken. |

Replay of the logged boxes, yaw, height and ToF of `track-05` through the controller as flown and as changed, with the logged commands as what was sent: the estimated height of the target stays within 1.01–2.22 m instead of −0.28–2.28 m, its estimated vertical speed (95th percentile) falls from 0.55 to 0.21 m/s, and 23 changes of the floor are taken out of the reading. At the first jump (6.5–7.5 s) the changed controller wants +2, −15 and −18 units of up/down where the flown one wanted +12, +9 and −35. After that the replay says little: the aircraft really went down and up on the flown commands, and the print was moved by hand. In the first 3 s, with the target still, the changed controller wants 7 to 28 units of clockwise yaw, toward the normal 9° away.

## The December 9 flight

`runs/track-06`, the tracker after the December 7 changes. `runs/track-07` and `runs/track-08` ended before takeoff with the battery at 45% and 44%. Outcome `tracked`: 26 s of probe, 30 s of tracking, normal landing.

**Heading.** The probe ended at the yaw of the arrival (−19°; its two yaw samples were 0.28 and 0.61°/s per unit, so the pulses again did not cancel, and the turn back did). While tracking, the heading was 0.8° off the wall normal in the median and 7.8° at most (December 7: 9° in the median). The height reading stayed within 157–198 cm; the controller took at most 0.10 m off it as floor. 57 ticks were in `hold` and 19 in `hover`, 3.8 s without the target; the detector gave 15.8 results a second. The rest of the tracking rows is not analysed.

**The approach took 71 s and 23 commands** from the first sighting to `arrived` (December 7: 92 s and 28 commands, then 36 s and 11). The planner's code is that of December 3; the 10 cm sideways tolerance was in force as on December 7. Against the 11 commands of `track-05`:

| Part | Commands | What happened |
|---|---|---|
| Search and way in | +3 | The target was not in the first view (`ccw 30`), and it was farther: four steps forward instead of two. |
| Sideways centering | +2 | After facing the wall normal the target was 17 cm to the side: `left 37`, `right 20`, once. December 7 needed six such pairs with the 4 cm tolerance. |
| To 0.50 m | +1 | `forward 40`, `forward 31`, ending at 0.558 m. |
| Height at 0.56 m | +2 | 5 cm too low with 5 cm of room under the height limit: `down 20`, `up 25`. After `down 20` the target was out of view. |
| Distance at 0.56 m | +4 | The arrival is 0.50 m within 5 cm; 0.558 m is 0.8 cm outside. `back 20`, `forward 25` ended at 0.567 m (the forward step travelled 14 cm), `back 20`, `forward 26` at 0.487 m. |

The last 10 commands and 22 s brought the aircraft from 1.14 m, centered and square, to 0.50 m within 5 cm. Tracking then stepped back 41 cm to 0.85 m.

Change: the approach of a tracking flight ends near the tracking distance (`APPROACH_INSIDE_M` and the constants after it in `objectpilot/track_flight.py`). Its stand-off is 10 cm inside the tracking distance, 0.80 m for 0.9 m, and at most 0.85 m; it is reached within 20 cm, so a correction is a single step of 20 cm or more or none, never a pair; the height may be 10 cm off. The step back remains for an arrival inside 0.80 m. From 1.00 m the probe's backward pulse stays about inside the forward ToF's 1.2 m. The approach flown alone is unchanged. The flight writes the settings it uses as a note (`approach before tracking: ...`); the start row of `fly` holds those of the approach alone, which is why the logs of December 7 and 9 say 0.04 m for a sideways tolerance that was 0.10 m.

The same 100 starts of the test world with both arrivals (`still`, seeds 60000–60099), from the first sighting to the start of the probe:

| | Arrival at 0.50 m within 5 cm | Arrival at 0.80 m within 20 cm |
|---|---|---|
| Commands, median / 9 in 10 / most | 22 / 29 / 37 | 18 / 24 / 30 |
| Seconds, median / 9 in 10 / most | 56 / 79 / 93 | 46 / 59 / 70 |
| Commands in the final phase, median / most | 2 / 9 | 0 / 1 |
| Flights with 4 or more commands in the final phase | 23 | 0 |
| Steps back before the probe | 108 in 99 flights | 21 |
| Forward ToF at the arrival, least / median / most | 0.45 / 0.51 / 0.57 m | 0.66 / 0.86 / 1.01 m |
| Closest to the wall in a flight | 0.44 m | 0.56 m |

Tracked to the end: 99 of 100 with either. Not removed: the height correction far from the wall (`down 20`, `up 36` at the start of this flight, about 10 s) and the planner's pairs for corrections under 20 cm in general.

### The searches of December 9 that found nothing (`runs/track-09`, `runs/track-10`)

Two more flights that day, in another room, with a print of a yellow cup on a whiteboard. Neither saw the target: the detector returned no box in any frame. `runs/track-11` did not take off (the confirmation was not typed).

- `track-09`: the search looked at the start view, 28° to the left and 30° to the right of it. The print was in none of them. Ctrl+C ended the flight 9 s after the search began, before the next turn.
- `track-10`: the first search turn, `ccw 30`, turned the aircraft 93° (state yaw 7° to −86°, 2.25 s for the reply; the saved frames agree). Of the 14 search turns of these four flights it is the only one more than 3° off its command; the log does not show why. The planner counted the 30° it had commanded and went on with `cw 60`, which ended at −27°. The two views were 59° apart, with a field of view of 54°. The print was at about −54°, between them: in the view at −27° only a strip of the sheet shows at the left edge. The other ten views of the full turn at 170 cm do not contain it. The flight was stopped with Ctrl+C after the descent to the 110 cm level.

Whether the detector boxes this print when it is whole in the frame is not known from these logs.

Change, in the planner (`objectpilot/stepwise.py`, this checkout only): with IMU yaw the next search turn makes up what the last one missed. After `ccw 30` that turned 93° it commands `cw 123`, to the view 30° right of the start, instead of `cw 60`. A turn that fell short is made up the same way. A look at a candidate between two search turns is not made up for, and without yaw readings the steps are the fixed ones. Tested, not simulated (on request) and not flown.

## Two targets, then tracking (December 10)

The demonstration flight: two spoken targets, the approach to the first, the approach to the second, tracking of the second. Until December 10 the tour of two prints ([STEP_APPROACH.md](STEP_APPROACH.md), "Two prints in one flight") was in another checkout and had never been joined to tracking. The tour's commit is merged into this one, and `objectpilot.track_flight` accepts the tour's options (`--targets`, `--listen`, several `--class-name`, `--transit-m`, `--close-m`). Simulated first, then flown four times on December 10 (below).

- The first target is approached as in a tour flown alone: to 0.50 m, a pause of two looks, then the crossing along the wall.
- The last target's planner gets the arrival of a tracking flight (0.80 m within 0.20 m, 10 cm sideways and in height), through `last_config` of `TourPlanner`.
- The last target is tracked if the aircraft arrived in front of it, also when an earlier target was not reached; the log then has a note `tour ended partial: ...`. If the last target is not reached the flight lands as a tour does.
- The tour's limits apply before tracking: 420 s, 60% battery at takeoff.

```bash
python -m objectpilot.voice --vocabulary configs/voice_targets_prints.json listen --targets 2
python -m objectpilot.track_flight simulate --targets 2 --free-height --noise configs/tt_step_noise_measured.json --episodes 20 --motions side_slow --out runs/demo-sim
python -m objectpilot.track_flight fly --free-height --listen --targets 2 --vocabulary configs/voice_targets_prints.json --weights models/yolo11s_prints.pt --single-pass --track-seconds 30 --out runs/demo-01
python -m objectpilot.track_flight summary runs/demo-01/flight.jsonl
```

The first line tests the microphone without the aircraft, the second flies the whole sequence in the test world. `--vocabulary configs/voice_targets_prints.json` is needed with the fine-tuned weights also when the names are typed (`--class-name cup backpack` instead of `--listen --targets 2`): with the default file the word backpack means the class `handbag`, which the fine-tuned model never returns.

In the test world, 100 starts for each of two motions of the second print (seeds 60000 to 60099, measured step noise, free height):

| Motion of the second print | Both reached, then tracked | In frame, median / worst | Behind RMS, median | Flight time, median / 9 in 10 / longest |
|---|---|---|---|---|
| `side_slow` | 99 of 100 | 100% / 100% | 0.09 m | 147 s / 188 s / 280 s |
| `side_back` | 99 of 100 | 100% / 95% | 0.31 m | 151 s / 192 s / 284 s |

The hundredth start is the one where the search finds nothing. The closest the aircraft came to the wall was 0.42 m. The test world's prints are found by a perfect detector; what the fine-tuned detector does in the room is in [DETECTOR.md](DETECTOR.md).

Flown once, December 10 (`runs/demo-01`), with the third command above: the words "bag cup" were heard as backpack, then cup; the survey saw both prints in three views; the backpack print was reached at 0.54 m after 26 commands (3 of them the survey) and the cup print at 1.00 m after 10 more; the cup print was tracked for 30 s; normal landing. Outcome `tracked`, no error and no timeout. The fine-tuned model alone scored the target 0.93 or more in every look that showed it whole (0.54 and 0.85 in the two where the frame's edge cut it).

Where the 94 s from the end of the climb to the start of tracking went:

| | Seconds |
|---|---|
| The 36 commands themselves | 48 |
| The look after each command (0.5 s settle, six frames, six ToF readings; 1.05 s in the median) | 39 |
| Looks without a command (arrival holds, the pause at the first print) | 4 |
| Deciding (0.02 s in the median) | under 1 |
| The rest | about 3 |

By what the commands were for, with their looks: steps toward the wall 21 s (7 commands), sideways centering at the first print 12 s (two pairs: the first print keeps the 4 cm tolerance) and 3 s at the second, the two ToF sweeps 18 s (10 turns), height corrections 12 s (4, among them a pair `down 20`, `up 25` for 5 cm), turns of 3 to 4° to face the print 8 s (5), the survey 7 s (3), the crossing 6 s (2).

The two sweeps put the wall normal 11° apart (state yaw −30° at the backpack print, −19.5° at the cup print, 0.6 m along the same wall). Which one is right is not known from the log.

Changed after this flight, on request without a simulation run; unit-tested, **not simulated and not flown**:

- The earlier targets of a tour get the sideways and height tolerances of the last one (10 cm each). Their stand-off stays 0.50 m within 5 cm. Before the flight, with these two tolerances on every target, the test world went from 118 s to 99 s in the median from the climb to tracking, and 100 of 100 starts tracked.
- The look after a command is shorter in a tracking flight (`LOOK_SETTLE_S` and the two constants after it in `objectpilot/track_flight.py`): 0.3 s to settle instead of 0.5 s; the look ends after three frames that agree on the target, at any target size when `--single-pass` is on, and goes on to six while they do not; three forward-ToF readings instead of six. Expected from the flight's numbers: about 0.4 s less for each of 36 commands. The hold that confirms an arrival is three looks as before, so it is shorter as well, about 0.5 s instead of 1 s.
- The approach flown alone (`objectpilot.step_approach`) keeps its looks and tolerances.

### The flights with these changes (`runs/demo-02`, `runs/demo-03`, December 10)

`runs/demo-02` was stopped with Ctrl+C after 42 s: from that start the backpack print was 0.06 of the frame high and the survey ended without the cup print. `runs/demo-03` flew the whole sequence, outcome `tracked`.

| | `demo-01` | `demo-03` |
|---|---|---|
| From the end of the climb to tracking | 94 s | 80 s |
| Commands in that time | 36 | 37 |
| Look after a command, median | 1.05 s | 0.55 s |
| All looks after commands | 39 s | 24 s |
| Looks that ended after three frames | none | 39 of 46 |

The first print still took 22 commands, among them four height corrections and ten turns of the ToF sweep.

**The print went up and the aircraft did not follow.** From 12.8 s of tracking the print was raised from 1.8 m to about 2.0 m (its box went from 0.31 to 0.09 of the frame height and was cut by the top edge; then 1.9 s without a box). The aircraft was at 190 to 195 cm by its height reading, which is the planner's height limit, and tracking had the same limit: the up/down command was 0 for those 4 s. At 20 s it happened again after the aircraft had followed the print down to 1.56 m: it climbed at its cap back to the limit and stopped there. A replay of the log with a limit of 220 cm wants the full climb (34 units) through those seconds.

A second thing made the limit bind earlier in the last 5 s: the controller's own height was 9 cm above the reading (1.92 to 1.97 m against 181 to 190 cm). At the up/down cap the aircraft moved at 27 cm/s where the model has 20, the reading steps by 5 cm, and the floor rule (8 cm, 0.10 m/s) took the difference for a change of the floor seven times, with nothing on the floor.

Changes, unit-tested and replayed on the logs, and flown once the same day (`runs/demo-04`, below):

- `--track-max-height-cm` (150 to 250): how high the aircraft may climb after the target while tracking. Without it tracking keeps the approach's limit of 190 cm. The flight layer's own height limit rises with it (30 cm above). The ceiling and the lamps have to be 50 cm above the value; nothing on the aircraft senses them.
- The floor rule is 15 cm and 0.15 m/s (`height_jump_m`, `height_slack_ms`). Replayed: no floor change in `demo-01`, `demo-03` and `track-06`, where nothing was on the floor, and ten over the real things of `track-05`.

### The flight with the higher limit (`runs/demo-04`, December 10)

Flown with `--track-max-height-cm 220`, the other options as in `runs/demo-03`. Outcome `tracked`, no error and no timeout.

- The survey took 11 views and almost a full turn (20 s): the first view, 28° left of the start, showed the backpack print at the frame's edge (a weak sighting), and the search went on clockwise until view 11 showed both prints. 48 commands and 99 s from the end of the climb to tracking (`demo-03`: 37 and 80 s); the look after a command took 0.64 s in the median, and 43 of 57 looks ended after three frames.
- The arrivals: forward ToF 0.52 m at the backpack print and 0.91 m at the cup print.
- Tracking, 30 s: 580 of 585 ticks in `track`, the longest time without a new box 0.8 s. The print was moved about a metre to either side and up and down. The height reading went from 168 cm up to 224 cm and down to 145 cm: the aircraft climbed past 190 cm after the print, which it could not do in `demo-03`, and followed it down and up again.
- One change of the floor was taken, 0.23 m at 12.2 s: the reading rose from 203 to 224 cm in a third of a second, 12 cm of it in one tick, and was back at 214 cm a tenth of a second later. After it the controller's own height stayed 0.2 m under the reading to the end. What was under the aircraft there is not known from the log.
- The up/down command reversed 1.2 times a second above 5 units (`demo-03`: 0.4), the left/right command 0.4 times. The heading was 3.2° off the wall normal in the median and 22° at most.

The rest of the log is not analysed.

## Simulation

The test worlds are geometry with a response of assumed form (delay, first-order lag, dead band), not a flight model. The numbers are those of the December 3 flight: 1.1 cm/s forward and back, 0.5 cm/s up and down, 0.5°/s per unit, delay 0.25 s, lag 0.45 s, video delay 0.22 s, detector 0.06 s per frame. Assumed: 1 cm/s left and right (the December 7 probes read 1.2), dead band 2 units, 0.8 s without response after the first command that is not zero (the probe's first pulse turns 39% as far as its second; the flights: 0%, 61%, 25%), the wall normal handed over with an error of 2° (standard deviation), state at 10 Hz, 4% dropped detections, a sheet box in 8% of the frames, hover drift 1.5 cm/s, no detection of a box under 0.08 of the frame height.

```bash
python -m objectpilot.tracksim --episodes 20 --out runs/track-sim
python -m objectpilot.track_flight simulate --episodes 100 --free-height --noise configs/tt_step_noise_measured.json --out runs/track-flight-sim
```

The tables of the first version (before the flight) used an aircraft twice as fast in yaw and up/down and with half the delay. They are not comparable with these and were removed.

### Tracking alone (`objectpilot.tracksim`, seeds 70000–70019)

Medians over 20 starts per target motion, measured from 2 s after the target starts to move. "Behind" is the RMS distance from the place the aircraft should hold (0.9 m in front of the target). "Vertical" is measured from the image height at the start. "Predict" is the controller above; "react" is the same controller without delay compensation, without the commands already sent and without the velocity term.

| Target motion | In frame, predict / react | Bearing RMS, predict / react | Vertical RMS, predict / react | Behind RMS, predict / react | Closest to the target, predict / react |
|---|---|---|---|---|---|
| `still`: still | 100.0% / 100.0% | 1.2° / 1.6° | 0.3° / 0.4° | 0.04 m / 0.05 m | 0.83 m / 0.83 m |
| `side_slow`: sideways 0.15 m/s for 1.2 m | 100.0% / 100.0% | 5.6° / 8.8° | 0.3° / 0.4° | 0.09 m / 0.15 m | 0.83 m / 0.83 m |
| `side`: sideways 0.30 m/s for 1.5 m | 100.0% / 100.0% | 9.9° / 10.6° | 0.6° / 1.0° | 0.26 m / 0.31 m | 0.83 m / 0.81 m |
| `side_back`: sideways 0.25 m/s, 0.8 m out, back through the start and back | 100.0% / 89.8% | 13.1° / 13.5° | 0.5° / 1.3° | 0.33 m / 0.42 m | 0.82 m / 0.82 m |
| `sway`: sideways sine, up to 0.31 m/s, period 8 s | 100.0% / 96.4% | 13.7° / 14.3° | 0.6° / 1.3° | 0.27 m / 0.35 m | 0.83 m / 0.83 m |
| `bob`: up and down sine, up to 0.21 m/s, period 6 s | 100.0% / 88.0% | 1.2° / 1.5° | 10.3° / 12.0° | 0.04 m / 0.05 m | 0.82 m / 0.79 m |
| `advance`: toward the aircraft 0.25 m/s for 0.6 m | 100.0% / 100.0% | 1.5° / 1.8° | 2.9° / 4.7° | 0.17 m / 0.21 m | 0.49 m / 0.45 m |
| `retreat`: away 0.8 m and back past the start at 0.20 m/s | 100.0% / 100.0% | 1.4° / 2.0° | 3.4° / 4.4° | 0.25 m / 0.28 m | 0.43 m / 0.40 m |
| `vertical`: up and down 0.15 m/s, 0.3 m | 100.0% / 100.0% | 1.2° / 1.6° | 12.0° / 12.7° | 0.05 m / 0.06 m | 0.80 m / 0.81 m |
| `walk`: random walk in all three axes | 100.0% / 100.0% | 8.0° / 10.7° | 2.8° / 4.0° | 0.16 m / 0.21 m | 0.72 m / 0.71 m |
| `dart`: sideways 0.70 m/s for 1.0 m | 84.5% / 82.3% | 8.4° / 9.8° | 0.7° / 1.7° | 0.47 m / 0.49 m | 0.81 m / 0.77 m |

What the comparison shows:

- A still target is held with a bearing RMS of 1.2° (react: 1.6°). Commands above 5 units do not reverse (0.1 times a second after the probe).
- A target moving steadily at 0.15 m/s is followed 9 cm behind, and sits 5.6° off the image center while it moves: the aircraft no longer turns to center it. At 0.30 m/s, which is the sideways cap, the aircraft trails by a quarter of a metre and keeps the target in view by turning up to 13° off the normal.
- A change of direction is followed about 1.5 s late: video delay, detector, filter, command delay and lag add up. `side_back` stays in the frame now (89% before the heading was held).
- **Oscillations with a period of 6 to 8 s are not followed in phase.** In `sway` the bearing error is as large as without prediction. In `bob` and `vertical` the vertical error (10° and 12°) is no smaller than if the aircraft did not move up and down at all (9° and 11°): up/down is the slowest channel (0.20 m/s at its cap) and a constant-velocity prediction over 0.7 s overshoots at every turn. An up and down sine of half the speed (period 12 s) was followed with 4° RMS before the December 7 changes; not run again.
- The reactive controller holds the heading in the same way now, so the two differ less than before in the sideways motions.
- The closest approaches are in `advance` and `retreat`, where the target comes at the aircraft at 0.20–0.25 m/s and the aircraft backs away 0.7 s late.

### The tracker as flown on December 7 against the changed one (`objectpilot.tracksim`, seeds 70000–70019)

Both after the probe. "Flown": the frame is the heading the probe leaves, the yaw points at the target, the height reading is the height. The last column is a second run with two things 60 cm high and 50 cm wide on the floor, 0.3 to 0.8 m to either side of the start. The wall normal is the heading 0 of the test world.

| Target motion | Off the wall normal, median, flown / changed | Largest, flown / changed | In frame, flown / changed | Bearing RMS, flown / changed | Reversals a second, flown / changed | Vertical RMS over things on the floor, flown / changed |
|---|---|---|---|---|---|---|
| `still` | 2.5° / 1.7° | 4.6° / 1.8° | 100.0% / 100.0% | 0.9° / 1.1° | 1.20 / 0.10 | 0.4° / 0.3° |
| `side_slow` | 4.3° / 1.6° | 9.3° / 1.7° | 100.0% / 100.0% | 3.4° / 5.0° | 0.85 / 0.14 | 1.1° / 0.3° |
| `side` | 9.9° / 5.3° | 25.9° / 14.4° | 100.0% / 100.0% | 7.7° / 8.5° | 0.66 / 0.46 | 1.7° / 0.6° |
| `side_back` | 16.5° / 7.4° | 36.5° / 19.3° | 91.1% / 100.0% | 9.2° / 12.1° | 0.50 / 0.39 | 3.2° / 0.6° |
| `sway` | 14.2° / 4.7° | 26.6° / 14.3° | 100.0% / 100.0% | 11.4° / 11.7° | 0.33 / 0.28 | 2.2° / 0.6° |
| `bob` | 2.4° / 1.8° | 4.5° / 1.8° | 100.0% / 100.0% | 0.9° / 1.2° | 1.14 / 0.07 | 10.0° / 10.0° |
| `advance` | 2.6° / 1.7° | 4.9° / 1.8° | 100.0% / 100.0% | 1.2° / 1.2° | 1.00 / 0.10 | 2.6° / 2.7° |
| `retreat` | 2.5° / 1.8° | 5.7° / 1.8° | 100.0% / 100.0% | 1.2° / 1.4° | 1.05 / 0.10 | 3.3° / 3.3° |
| `vertical` | 2.5° / 1.8° | 4.3° / 1.8° | 100.0% / 100.0% | 0.9° / 1.2° | 1.00 / 0.07 | 11.8° / 11.7° |
| `walk` | 6.3° / 1.8° | 19.2° / 9.2° | 100.0% / 100.0% | 8.5° / 8.0° | 0.70 / 0.28 | 3.7° / 3.1° |
| `dart` | 5.5° / 4.6° | 47.5° / 47.0° | 86.3% / 85.0% | 10.5° / 10.1° | 0.60 / 0.20 | 1.9° / 1.0° |

- The heading stays within 2° of the normal for a still or slow target, where the tracker as flown drifted to 2–4° in the median and 5–9° at most. This world's probe leaves 5° behind; the flights' left 3°, 5° and 9°.
- While the aircraft trails a fast target it turns after it (`side`, `side_back`, `sway`, `dart`), half as far as before, and comes back.
- The target sits farther from the image center while it moves slowly (5.0° against 3.4° in `side_slow`), and stays in the frame.
- Over the things on the floor the vertical error with the changed height is that of the run without them; as flown it was 2 to 5 times larger and the up/down command reached its cap of 40 units.

### Other worlds (`objectpilot.tracksim`, all 11 motions × 20 starts each)

The same controller in worlds that differ from the estimate, without and with the probe.

| World | In frame, no probe / probe | Bearing RMS, no probe / probe | Off the wall normal, median, no probe / probe | Target lost (of 220), no probe / probe | Closest to the target, no probe / probe | Stopped by the probe |
|---|---|---|---|---|---|---|
| as estimated from the flights | 97.8% / 97.9% | 5.6° / 5.0° | 2.5° / 3.0° | 0 / 0 | 0.43 m / 0.40 m | 0 |
| half the speed per unit, all channels | 93.8% / 97.0% | 10.8° / 7.8° | 3.0° / 3.0° | 0 / 0 | 0.18 m / 0.23 m | 0 |
| twice the speed per unit, all channels | 94.7% / 98.0% | 5.3° / 6.0° | 2.2° / 1.7° | 0 / 1 | 0.36 m / 0.43 m | 0 |
| left/right 0.5 cm/s per unit (half) | 97.7% / 97.7% | 8.9° / 7.8° | 3.6° / 3.4° | 0 / 0 | 0.43 m / 0.41 m | 0 |
| left/right 2 cm/s per unit (twice) | 97.8% / 98.0% | 5.4° / 4.6° | 2.1° / 2.7° | 0 / 0 | 0.43 m / 0.41 m | 0 |
| delay 0.40 s, lag 0.80 s | 89.4% / 90.1% | 7.0° / 6.4° | 3.9° / 3.5° | 0 / 0 | 0.26 m / 0.30 m | 0 |
| delay 0.10 s, lag 0.25 s | 99.0% / 99.0% | 5.0° / 4.5° | 2.0° / 2.1° | 0 / 0 | 0.45 m / 0.42 m | 0 |
| video delay 0.40 s | 95.2% / 96.3% | 6.0° / 5.5° | 2.7° / 3.3° | 0 / 0 | 0.37 m / 0.37 m | 0 |
| video delay 0.10 s | 98.4% / 98.4% | 5.3° / 4.7° | 2.5° / 3.0° | 0 / 0 | 0.42 m / 0.40 m | 0 |
| detector 0.20 s per frame | 85.3% / 86.2% | 8.8° / 8.0° | 2.6° / 3.0° | 0 / 0 | 0.27 m / 0.28 m | 0 |
| dead band 6 units | 97.7% / 97.9% | 6.0° / 5.0° | 2.6° / 3.7° | 0 / 0 | 0.43 m / 0.40 m | 0 |
| twice the box noise, 15% dropped detections, drift 3 cm/s | 97.1% / 97.5% | 5.5° / 5.7° | 2.5° / 3.3° | 0 / 0 | 0.34 m / 0.37 m | 0 |
| the sheet boxed in 35% of the frames | 97.8% / 97.9% | 5.5° / 4.9° | 2.9° / 3.0° | 0 / 0 | 0.45 m / 0.41 m | 0 |
| things 60 cm high on the floor, 0.3–0.8 m to either side | 97.8% / 97.9% | 5.5° / 5.0° | 2.5° / 3.0° | 0 / 0 | 0.43 m / 0.40 m | 0 |

- No probe stopped a flight. One run of 220 lost the target, with the probe in the world of twice the speed: in `retreat` the target came at the aircraft at 0.20 m/s to 0.35 m, the box was cut, and the aircraft turned away after it was found again at a wrong range. Before the December 7 changes the same world lost one run without the probe.
- The left/right speed per unit may be half or twice the assumed value without changing the time in frame. At half the speed the target sits farther from the image center (8–9°), because the aircraft no longer turns to center it.
- An aircraft slower than estimated (half the speed, or 0.8 s of lag) or a slow detector cannot back away in time from a target that comes at it at 0.20–0.25 m/s: the closest distance falls to 0.18–0.30 m. The flight layer lands at a forward ToF under 0.30 m held for 0.5 s. Do not walk the target toward the aircraft.
- A detector that needs 0.20 s per frame costs the most time in frame (85%).
- Frequent sheet boxes (35% of the frames) change nothing, and neither do the things on the floor.

### Approach, then tracking (`objectpilot.track_flight simulate`, seeds 60000–60099)

The full flight loop: `stepsim` free-height approach with the measured step noise and the arrival near the tracking distance, tracking without the probe and with the print moving along the wall. The controller has the speeds per unit of the test world, as it has those of the aircraft in flight. 100 flights for each of 9 motions.

| Target motion | Tracked to the end | In frame, median / worst | Behind RMS, median | Off the wall normal, median / worst flight | Closest to the target |
|---|---|---|---|---|---|
| `still` | 99 of 100 | 100.0% / 100.0% | 0.05 m | 1.4° / 5.9° | 0.80 m |
| `side_slow` | 99 of 100 | 100.0% / 100.0% | 0.09 m | 1.4° / 5.9° | 0.80 m |
| `side` | 99 of 100 | 100.0% / 100.0% | 0.22 m | 2.5° / 5.8° | 0.80 m |
| `sway` | 99 of 100 | 100.0% / 100.0% | 0.24 m | 3.4° / 6.2° | 0.80 m |
| `side_back` | 99 of 100 | 100.0% / 96.1% | 0.30 m | 5.2° / 7.9° | 0.80 m |
| `bob` | 99 of 100 | 100.0% / 81.4% | 0.06 m | 1.4° / 5.9° | 0.80 m |
| `advance` | 99 of 100 | 100.0% / 100.0% | 0.14 m | 1.4° / 5.9° | 0.55 m |
| `walk` | 99 of 100 | 100.0% / 98.8% | 0.15 m | 1.6° / 5.9° | 0.73 m |
| `dart` | 99 of 100 | 88.5% / 87.0% | 0.40 m | 2.1° / 6.1° | 0.80 m |

The 9 flights that did not track are one start (seed 60030) where the approach itself ends `not_found`, before any tracking. The closest distance of 0.80 m is the same in most motions, so it is the arrival; with the probe it was 0.68 m, in the probe's forward pulse. The heading is measured against the true wall normal of the test world, so it includes the error of the approach's own sweep. `dart` is faster than the caps allow; its worst flight kept the target in frame 86% of the time. A flight took 80 s in the median and 136 s at most, with 10 to 20 s of tracking; with the probe it took 105 s and 142 s, and with the probe and the arrival at 0.50 m 116 s and 164 s. All three tracked the same. The closest the aircraft came to the wall was 0.56 m (0.44 m before); a real flight with `--track-seconds 30` is longer, so start with 70% battery or more.

## Next flight

Setup, in addition to the approach's own:

- The target must be movable without anyone reaching in front of the aircraft: a print on a board that leans against the wall and has a handle or stick, or held from the side at arm's length. Hold it away from body and face.
- 1.5 m free on both sides of the target and behind the aircraft; nothing else in the room within about 6 m along the directions it can fly. **Nothing on the floor there either** (December 7: the height reading fell 83 cm over something under the aircraft).
- **Keep the target still until the arrival.** The approach now ends 0.6 to 1.0 m from the wall, not at 0.5 m, and tracking starts there at once, without the test moves, with a beep and the line `TRACKING: move the target.` With `--probe` the target must stay still for about 26 s more.
- Then move it sideways at under 0.2 m/s, stop, and move it back. Up and down only slowly (under 0.1 m/s). Do not move it toward the aircraft.

```bash
python -m objectpilot.track_flight fly --free-height --class-name cup --weights models/yolo11s_prints.pt --single-pass --track-seconds 30 --out runs/track-15
python -m objectpilot.track_flight summary runs/track-15/flight.jsonl
```

`fly` accepts every option of `step_approach fly` and these:

| Option | Default | Meaning |
|---|---|---|
| `--track-m` | 0.9 | Distance held, 0.7–1.1 m. |
| `--track-seconds` | 60 | Tracking time before landing, 10–120 s. |
| `--track-follow` | `strafe` | `strafe` or `yaw`, see above. |
| `--track-speed` | 1.0 | Scale of the caps, 0.5–1.3; no cap exceeds the allowlist. |
| `--track-latency` | 0.20 | Video delay in seconds. |
| `--track-feed-forward` | 0.5 | Share of the target velocity in the command. |
| `--probe` | off | Measure the rc response before tracking (26 s, target still) instead of using that of this aircraft's three probes. |

What to read from the log (`flight.jsonl`, 20 rows per second with `event: "track"`: the command, state, ToF, box and the controller's estimate; a frame is saved twice a second):

1. The note `approach before tracking` and the commands up to `arrived`: no step of the `final` phase but at most one forward, and at most one step back before the probe. The note `tracking setup`: the state yaw of the wall normal, against the yaw at that moment. The `rc probe` lines, and whether one says `heading not restored`.
2. `heading` in the rows: degrees off the wall normal. With a still or slowly moved target it should stay within about 3° (December 7: 9°). `summary` prints its median and largest value as `off_normal_deg`.
3. `floor` in the rows: anything but 0 means the height reading changed faster than the aircraft can fly. The up/down command should not answer it (December 7: at its cap).
4. With the target moved sideways and stopped: how far the aircraft trails, how far the target sits from the image center meanwhile, and whether the aircraft swings past the stop.
5. Commands of 5 units or less: whether the last few degrees to the normal are ever turned (open, see the first flight of December 7).

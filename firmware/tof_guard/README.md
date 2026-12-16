# Range guard firmware for the TT expansion controller

Firmware for the ESP32-D2WD open-source controller of the RoboMaster TT with the ranging and
LED-matrix module. It replaces the stock sketch. It does three things on the controller,
without the laptop:

1. **Reads the forward range sensor fast.** Our own VL53L0X driver (`op_vl53l0x.h`) at the
   sensor's 20 ms minimum timing budget: about 45 readings a second against 5 with the stock
   200 ms budget. Each reading carries the device's range status and signal rate.
2. **Requests braking when armed.** `op_guard.h` predicts the range one aircraft response time ahead
   (0.7 s by default) from the median of the last three readings and their closing speed, and
   sends `rc 0 0 0 0` and `stop` to the flight controller when the prediction falls below the
   stop distance. It also brakes once when the sensor stops answering and, if asked, when the
   laptop has been silent too long. The laptop reads the result in the next status reply.
3. **Shows the state.** The 8 x 8 matrix shows the planner's state as a letter, the step within
   it, the range and the battery; the top LED shows the guard's state (`op_display.h`).

## Measurements in the final report

The [final report](../../report/objectPilot_report_v3.pdf) is the source for the results below
(Sections 3.6, 4.2, 4.3 and 7.2-7.3). These are historical results. The repository contains
the firmware, measurement tools and regression tests. The original trial logs are not bundled.

**ESP32 board.** The board passed 24 tests covering initialisation, calibration, continuous
ranging, display, command parsing and braking. The 20 ms sensor budget gave about 45 Hz.
One two-second window contained 95 distinct samples (47.5 Hz). An idle poll took one bus
transaction and a complete read took three. The 200 ms reference budget gives about 5 Hz.

**Flights.** All 31 flights used the forward range interface. The standard `EXT tof?` reply
alone does not identify the firmware or whether the guard was armed. In the four December 10
flights, the laptop received 633 replies to 636 ground and approach queries. In runs 01, 03
and 04, the laptop polled at 8.94-9.42 Hz and saw the value change 4.81-4.98 times/s.
Equal successive distances can be fresh samples. Of 823 tracking replies, only 12 had enough
recent data to fit closing speed. No range trip occurred during tracking.

**First brake request (Table 5b).** Each speed had 100 approaches from 1.20 m. Trigger time
and ToF range were measured on the ESP32. Clearance at rest was estimated per trial using
approach speed, the 0.25 s delay and the 0.45 s first-order lag measured in flight.

| Speed (m/s) | Median first trigger (m) | Trigger range (m) | Estimated median at rest (m) | Trips |
|---|---|---|---|---|
| 0.10 | 0.376 | 0.356-0.402 | 0.306 | 100 |
| 0.20 | 0.433 | 0.402-0.465 | 0.294 | 100 |
| 0.30 | 0.497 | 0.469-0.551 | 0.288 | 104 |

Four runs at 0.30 m/s had two distinct trips each. A repeated request during one trip does
not increase the trip count. In 100 separate tests with a change from 0.90 m to 0.25 m,
the median time to the first request was 32 ms (22-42 ms).

**Hardware in the loop (Table 5c).** In a separate experiment the ESP32 processed recorded
or generated inputs based on three December 10 profiles. The firmware loop ran every 2 ms.
Each profile had 100 wall-only trials and 100 trials with a 0.25 m obstacle signal lasting
0.5 s at varying times. The board issued one request in each of the 300 obstacle trials.

| Profile | Sample rate (Hz) | Speed fits per wall trial | Wall trials with a trip | Obstacle trials with a trip | Median onset to request |
|---|---|---|---|---|---|
| 01 | 47.59 | 1,398 | 0/100 | 100/100 | 32 ms |
| 03 | 47.60 | 1,421 | 0/100 | 100/100 | 32 ms |
| 04 | 47.62 | 1,414 | 0/100 | 100/100 | 32 ms |

The timing ends at the guard's brake decision. Direct measurement of aircraft travel after
the request at each speed remains future flight work. The forward beam cannot cover obstacles
beside or behind the aircraft.

## Files

| File | What it is |
|---|---|
| `objectpilot_guard/objectpilot_guard.ino` | The sketch: tasks, UART to the flight controller, commands |
| `objectpilot_guard/op_vl53l0x.h` | VL53L0X driver: initialisation, timing budget, non-blocking read with status |
| `objectpilot_guard/op_range_filter.h` | Last 16 readings: median, closing speed by least squares |
| `objectpilot_guard/op_guard.h` | The guard's state machine |
| `objectpilot_guard/op_display.h` | The matrix frame |
| `objectpilot_guard/op_protocol.h` | Commands from the laptop, replies to it |
| `host_test/` | Register model of the sensor, the tests, `run_tests.bat`, stub headers |
| `host_test/check_against_reference.py` | Compares our initialisation with the manufacturer's source |
| `../../src/objectpilot/onboard_guard.py` | Laptop side: commands, parsers, bench tool |

The five `op_*.h` files have no Arduino dependency: the bus and the clock are interfaces.

## The driver against the manufacturer's

The sensor is read in the stock sketch by `RMTT_TOF` of
[RoboMaster/RMTT_Libs](https://github.com/RoboMaster/RMTT_Libs) (commit `b8ece60`), a copy of
[pololu/vl53l0x-arduino](https://github.com/pololu/vl53l0x-arduino), which follows ST's API.
The initialisation writes are fixed by that API, so ours are the same: the checker flattens
`Init()`, `GetSpadInfo()` and `PerformSingleRefCalibration()` of the reference source (read as
text, never compiled) and compares them with what our driver wrote to the model: **136 writes
in the same order, the 123 with a fixed value equal**; then ours writes the timing budget.

What differs:

| | Stock (`RMTT_TOF`) | Ours |
|---|---|---|
| Timing budget | 200 ms | 20 ms (any value from 20 ms) |
| Read | Blocks until a reading is ready, up to 500 ms, holding the I2C lock | One short read; returns at once when nothing is ready |
| On a timeout | Returns 65535 **without releasing the I2C lock** (`ReadRangeContinuousMillimeters`), which stops the matrix too | No lock is held across a wait; a missing reading is a fault state |
| Per reading | Millimetres | Millimetres, device range status, signal rate, ambient rate, SPAD count |
| No target | 8190 kept as a range; `tof?` repeats the last value on 65535 | Marked invalid; `tof?` answers 8190, `g?` answers valid 0 |
| Bus errors | Ignored | Counted, reported by `dbg?` |

## The guard

States: disarmed (after boot), armed, tripped, fault.

- **Trip:** median of the last three readings (one outlier cannot trip it) minus closing speed
  times look-ahead is below `stop_mm` for two readings in a row.
- **While tripped:** the brake is repeated, at most ten times a second, each time the target is
  2 cm closer and still predicted inside the stop distance. This covers a laptop that has not
  seen the trip yet and keeps commanding forward.
- **Release:** 0.5 s of readings at or beyond `clear_mm`, or `EXT DIY ack`. "No target" does
  not release it.
- **Fault:** no reading for 250 ms (sensor stalled, module unplugged). One brake; back to armed
  when readings return.
- **Watchdog (optional):** silent laptop for `watchdog_ms`: one brake, then one a second.
- It can only brake. No command of the protocol moves the aircraft.

Defaults: stop 0.30 m (predicted clearance threshold), clear 0.40 m, look-ahead 0.7 s (the
aircraft's measured rc response: 0.25 s delay and 0.45 s lag).

## Protocol

The laptop sends `EXT DIY <words>`; the SDK passes `DIY <words>` to the controller (the stock
sketch registers `DIY` for user commands). These are our commands, not DJI's.

| Command | Reply |
|---|---|
| `EXT DIY trip?` | `opt <now_ms> <sequence> <armed_ms> <first_ms> <first_mm> <range_trips> <other_trips>` |
| `EXT DIY g?` | `opg <sequence> <age_ms> <mm> <valid> <state> <cause> <trips> <battery>` |
| `EXT DIY arm <stop_mm> <clear_mm> <lookahead_ms> <watchdog_ms>` | `opg ok` or `opg error` |
| `EXT DIY off`, `EXT DIY ack` | `opg ok` |
| `EXT DIY st <glyph 0-8> <step 0-8>` | `opg ok` |
| `EXT DIY dbg?` | `opd <budget_us> <period_ms> <complete> <other> <status> <signal> <bus_errors> <init>` |
| `EXT tof?` (standard) | `tof <mm>`: median of the last 0.2 s, 8190 without a target |
| `EXT version?` (identity) | `version objectpilot-guard-2` |

State 0 disarmed, 1 armed, 2 tripped, 3 fault. Cause 0 none, 1 range, 2 sensor, 3 watchdog.
Glyphs: 0 idle, 1 listen, 2 search, 3 approach, 4 arrived, 5 next target, 6 track, 7 land,
8 error. `sequence` counts readings since boot, so two replies with the same number hold the
same reading, and `age_ms` gives the time of measurement; the stock reply has neither.

Version 2 adds `trip?`. Its times are 32-bit ESP32 milliseconds. It latches the first
range decision and the three-reading median at that decision until the next arm. A zero
range-trip count means there was no range request. Sensor and watchdog trips have their
own combined count. The lifetime count in `g?` still includes all three causes.

On `step_flight fly`, `step_approach fly` and `track_flight fly`, the optional
`--guard-telemetry` flag checks identity, displays phase changes and records status
snapshots in `flight.jsonl`. It leaves arming to the operator. The planner continues to
query `EXT tof?`. The tracking loop has no extra network round trips per tick.
A failed telemetry request disables that optional channel. Aborts skip the display update.

## Display

```
row 0-4   state letter in columns 1-5: blue = guard armed, purple = disarmed;
          red "!" flashing = tripped, red "?" = sensor fault
row 0     column 7: the laptop was heard in the last second
row 5     step within the state (dim blue)
row 6     range, red: 1 light at 1.2 m, 8 lights at 0.2 m
row 7     battery: one light per 12.5 %; blue, purple from 30 %, red and flashing under 15 %
top LED   green armed, red tripped, magenta fault, off disarmed
```

## Independent host regression tests

```bat
firmware\tof_guard\host_test\run_tests.bat
python firmware\tof_guard\host_test\check_against_reference.py --reference <RMTT_Libs>\RMTT_TOF.cpp --header <RMTT_Libs>\RMTT_TOF.h --trace firmware\tof_guard\host_test\out\init_trace.txt
python -m pytest tests\test_onboard_guard.py
```

`run_tests.bat` needs the Visual Studio build tools (any C++11 compiler works: `g++ -std=c++11
test_main.cpp`). It also parses the sketch against stub Arduino and RMTT headers, which finds
syntax and type errors but is not a build for the board.

The 24 C++ tests in `host_test/` run on a PC with a scripted register model that produces
one sample every 21 ms. The CSV and display examples prefixed `host_` belong to this suite.
The following results describe its fixtures only. They are independent of the ESP32 tests
and do not supply the measurements in Tables 5b or 5c.

| Test | Result |
|---|---|
| Initialisation | Budget register 0x00D5 for 20 ms and 0x059A for 200 ms, as calculated by hand |
| Read | 95 readings in 2 s, each returned once, none lost; at most 3 bus transactions per poll, 1 when idle |
| Failed initialisation | No device, wrong ID, SPAD or calibration timeout, budget too short: each reported, none hangs |
| Wall appears at 0.30 m | Brake command 50 ms later (3 readings) |
| Closing at 0.30 m/s, defaults | Brake at 0.53 m; estimated clearance at rest 0.32 m |
| 2 min at the 0.50 m stand-off, 1 cm noise, 3 cm sway | No trip |
| One bad reading / three | No trip / trip |
| Empty space | No trip, no fault |
| Sensor stalls or bus fails | Fault within 0.28 s, one brake, recovery |
| Laptop silent, watchdog 1 s | Brake at 1.0 s, then one a second |

## Repeating measurements

Use the DJI RMTT board package and RMTT_Libs for the TT sketch. Keep a restore method for
the specific controller. Verify the version, start-up sensor status and 20000 us budget.
Keep the motors off for bench tests and monitor temperature. The laptop bench tool queries
identity before arming and disarms on exit when it armed the guard.

```sh
python -m objectpilot.onboard_guard bench --seconds 30
python -m objectpilot.onboard_guard bench --arm 0.30 0.40
```

For a new build, check command routing, bus errors and sensor noise under the test lighting.
Check UART replies on the laptop socket, particularly late acknowledgements. The software
boots disarmed and the laptop's own range limits remain in force.

### Capture and analysis

From the repository root with the project and its hardware extras installed, use a fresh
output path for each log. The throughput tool subtracts ESP32 timestamps and sample
counters, including wraparound. Network jitter can change the length of the window.
The approach tool arms only for each motor-off trial. Move the target from 1.20 m at
an independently measured speed and allow enough time to observe retrips.

```sh
python -m firmware.tof_guard.hardware_test.range_throughput --seconds 2 --out sensor.jsonl
python -m firmware.tof_guard.hardware_test.brake_response --motors-off --speed 0.20 --seconds 8 --trials 100 --out approach20.jsonl
```

For Table 5c use the **separate USB-only sketch** in `hardware_test/guard_hil/` on a bench
ESP32. Add the absolute path to `objectpilot_guard/` to the compiler include path, e.g.
`-I/path/to/objectpilot_guard`. The sketch uses the same guard and range filter with no
flight UART. It preloads each profile and schedules it on the board with a 2 ms loop delay.
The input CSV must contain `t_ms,mm` starting at 0 ms with increasing timestamps at the
intended input cadence (up to 4,096 rows, 120 s). Use 8190 for a missing target. The tool
requires an explicit input source, saves its hash and varies the obstacle onset using
`--seed`. A hardware run requires the actual board and an input file.

```sh
python -m firmware.tof_guard.hardware_test.hil_profiles --port COM5 --input profile01.csv --source recorded --profile 01 --out hil01.jsonl
python -m firmware.tof_guard.analysis.summarize_guard_results approach20.jsonl hil01.jsonl
```

Repeat with each speed and profile, passing all approach and HIL logs to the summarizer.
The separate sensor throughput log stands alone. For each approach the analysis integrates
the delay and exponential velocity decay analytically as `first_mm/1000 - speed_m_s * (0.25 + 0.45)`.
Compute medians from raw trials. Rounded table entries can differ by a millimetre from
this calculation on published medians. The scripts never substitute published numbers.
The HIL rate uses the intervals between the first and last inputs. Inspect maximum scheduling
lateness, sensor faults, early trips, misses, and repeat requests alongside decision time.

## Licences

`op_vl53l0x.h` reproduces ST's register sequence and tuning table as published in
pololu/vl53l0x-arduino and RMTT_Libs (BSD-3-Clause-Clear); the sketch uses RMTT_Libs for the
matrix, the top LED and the command shell.

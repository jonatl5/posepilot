# Range guard firmware for the TT expansion controller

Firmware for the ESP32-D2WD open-source controller of the RoboMaster TT with the ranging and
LED-matrix module. It replaces the stock sketch. It does three things on the controller,
without the laptop:

1. **Reads the forward range sensor fast.** Our own VL53L0X driver (`op_vl53l0x.h`) at the
   sensor's 20 ms minimum timing budget: about 45 readings a second against 5 with the stock
   200 ms budget. Each reading carries the device's range status and signal rate.
2. **Brakes by itself.** `op_guard.h` predicts the range one aircraft response time ahead
   (0.7 s by default) from the median of the last three readings and their closing speed, and
   sends `rc 0 0 0 0` and `stop` to the flight controller when the prediction falls below the
   stop distance. It also brakes once when the sensor stops answering and, if asked, when the
   laptop has been silent too long. The laptop reads the result in the next status reply.
3. **Shows the state.** The 8 x 8 matrix shows the planner's state as a letter, the step within
   it, the range and the battery; the top LED shows the guard's state (`op_display.h`).

**Status, 2026-12-14.** Written and tested on a PC against a register model of the sensor: 24
tests, all passing. **Not compiled for the board, not flashed, not flown.** The flights in the
report read the stock `EXT tof?`. Everything under "To check on the bench" below is open.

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

The four `op_*.h` files have no Arduino dependency: the bus and the clock are interfaces.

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

Defaults: stop 0.30 m (the laptop's own hard floor), clear 0.40 m, look-ahead 0.7 s (the
aircraft's measured rc response: 0.25 s delay and 0.45 s lag).

## Protocol

The laptop sends `EXT DIY <words>`; the SDK passes `DIY <words>` to the controller (the stock
sketch registers `DIY` for user commands). These are our commands, not DJI's.

| Command | Reply |
|---|---|
| `EXT DIY g?` | `opg <sequence> <age_ms> <mm> <valid> <state> <cause> <trips> <battery>` |
| `EXT DIY arm <stop_mm> <clear_mm> <lookahead_ms> <watchdog_ms>` | `opg ok` or `opg error` |
| `EXT DIY off`, `EXT DIY ack` | `opg ok` |
| `EXT DIY st <glyph 0-8> <step 0-8>` | `opg ok` |
| `EXT DIY dbg?` | `opd <budget_us> <period_ms> <complete> <other> <status> <signal> <bus_errors> <init>` |
| `EXT tof?` (stock) | `tof <mm>`: median of the last 0.2 s, 8190 without a target |
| `EXT version?` (stock) | `version objectpilot-guard-1` |

State 0 disarmed, 1 armed, 2 tripped, 3 fault. Cause 0 none, 1 range, 2 sensor, 3 watchdog.
Glyphs: 0 idle, 1 listen, 2 search, 3 approach, 4 arrived, 5 next target, 6 track, 7 land,
8 error. `sequence` counts readings since boot, so two replies with the same number hold the
same reading, and `age_ms` gives the time of measurement; the stock reply has neither.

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

## Tests on the PC

```bat
firmware\tof_guard\host_test\run_tests.bat
python firmware\tof_guard\host_test\check_against_reference.py --reference <RMTT_Libs>\RMTT_TOF.cpp --header <RMTT_Libs>\RMTT_TOF.h --trace firmware\tof_guard\host_test\out\init_trace.txt
python -m pytest tests\test_onboard_guard.py
```

`run_tests.bat` needs the Visual Studio build tools (any C++11 compiler works: `g++ -std=c++11
test_main.cpp`). It also parses the sketch against stub Arduino and RMTT headers, which finds
syntax and type errors but is not a build for the board.

The model produces a reading every 21 ms from a scripted scene. Results:

| Test | Result |
|---|---|
| Initialisation | Budget register 0x00D5 for 20 ms and 0x059A for 200 ms, as calculated by hand |
| Read | 95 readings in 2 s, each returned once, none lost; at most 3 bus transactions per poll, 1 when idle |
| Failed initialisation | No device, wrong ID, SPAD or calibration timeout, budget too short: each reported, none hangs |
| Wall appears at 0.30 m | Brake command 50 ms later (3 readings) |
| Closing at 0.30 m/s, defaults | Brake at 0.53 m; with the measured response model the aircraft stops at 0.32 m |
| 2 min at the 0.50 m stand-off, 1 cm noise, 3 cm sway | No trip |
| One bad reading / three | No trip / trip |
| Empty space | No trip, no fault |
| Sensor stalls or bus fails | Fault within 0.28 s, one brake, recovery |
| Laptop silent, watchdog 1 s | Brake at 1.0 s, then one a second |

These are properties of the code against our model of the sensor and of the aircraft. They say
nothing yet about the real sensor's noise at 20 ms or the real aircraft's braking.

## To check on the bench, in this order

Keep a way back first: DJI's tools restore the factory firmware; do not flash without one.

1. **Build and flash.** Arduino IDE, DJI's RMTT board package, RMTT_Libs. The USB log prints
   `objectpilot-guard-1: sensor ok, budget 20000 us`.
2. **Do the commands arrive?** `python -m objectpilot.onboard_guard bench --seconds 30`, motors
   off. Unknown until tried: whether the delivered flight controller passes `EXT DIY ...`.
3. **Sensor.** `dbg?`: reading period (expected 21-24 ms), share of status 11, bus errors.
   Then repeat the November 7 grid with `python -m objectpilot.tof_bench` through `EXT tof?`
   and compare bias and noise with the stock numbers (0.7-3.5 mm at 200 ms). Noise at 20 ms is
   not measured; ST lists 20 ms as its high-speed profile with lower accuracy.
4. **Guard, motors off.** `bench --arm 0.30 0.40`, move a board towards the sensor at walking
   pace: trip distance, the display, the top LED, the trip counter.
5. **Replies on the laptop's socket.** The laptop receives replies to the controller's own
   traffic (the stock firmware's `unknown command: keepalive` lines showed that). A brake makes
   the flight controller answer `stop`; that `ok` may be taken for the answer to a laptop
   command in flight. Log every line during step 4 with motors on the ground and decide how the
   flight link must treat it.
6. **Braking in the air.** Hover in rc at 0.2 m/s towards a soft wall, guard armed, laptop
   floor rule still on: where does it stop against the simulated 0.32 m?
7. **Temperature.** The controller shut down at 99 C on the bench with motors off (November
   7); a 45 Hz loop is more work than a 5 Hz one.

Only then switch a flight loop over (tracking first: it already polls nine times a second).
`GuardSession.show(phase)` and `poll()` in `onboard_guard.py` are the two calls it needs.

## Licences

`op_vl53l0x.h` reproduces ST's register sequence and tuning table as published in
pololu/vl53l0x-arduino and RMTT_Libs (BSD-3-Clause-Clear); the sketch uses RMTT_Libs for the
matrix, the top LED and the command shell.

// Host tests of the guard firmware's portable code against a register model of
// the sensor. Build and run with run_tests.bat (MSVC) or:
//   g++ -std=c++11 -Wall -o guard_tests test_main.cpp && ./guard_tests
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <vector>

#include "fake_vl53l0x.h"
#include "../objectpilot_guard/op_range_filter.h"
#include "../objectpilot_guard/op_guard.h"
#include "../objectpilot_guard/op_display.h"
#include "../objectpilot_guard/op_protocol.h"

static int checks = 0, failures = 0;
static const char *current = "";

#define CHECK(cond) do { checks++; if (!(cond)) { failures++; \
  printf("  FAIL %s line %d: %s\n", current, __LINE__, #cond); } } while (0)
#define CHECK_EQ(a, b) do { checks++; long long _a = (long long)(a), _b = (long long)(b); \
  if (_a != _b) { failures++; printf("  FAIL %s line %d: %s = %lld, expected %lld\n", \
  current, __LINE__, #a, _a, _b); } } while (0)
#define CHECK_NEAR(a, b, tol) do { checks++; double _a = (double)(a), _b = (double)(b); \
  if (_a < _b - (tol) || _a > _b + (tol)) { failures++; \
  printf("  FAIL %s line %d: %s = %.1f, expected %.1f +/- %.1f\n", \
  current, __LINE__, #a, _a, _b, (double)(tol)); } } while (0)
#define TEST(name) static void name(); static void run_##name() { current = #name; name(); } \
  static void name()

// ---- a small deterministic noise source -------------------------------------
struct Lcg {
  uint32_t s;
  explicit Lcg(uint32_t seed) : s(seed) {}
  uint32_t next() { s = s * 1664525u + 1013904223u; return s >> 8; }
  int uniform(int half_width) {              // [-half_width, half_width]
    if (half_width == 0) { return 0; }
    return (int)(next() % (uint32_t)(2 * half_width + 1)) - half_width;
  }
};

// ---- the scene the fake sensor looks at --------------------------------------
struct Scene {
  double range_mm;       // true distance to the wall
  double speed_mm_s;     // closing speed, positive towards the wall
  int noise_mm;          // uniform half-width added to each reading
  bool target;           // false: nothing in range
  int spike_at;          // reading index that returns spike_mm (-1: none)
  int spike_len;
  int spike_mm;
  int readings;
  uint32_t last_t;
  Lcg rng;
  Scene() : range_mm(1000), speed_mm_s(0), noise_mm(0), target(true), spike_at(-1), spike_len(1),
            spike_mm(0), readings(0), last_t(0), rng(12345) {}
};

static int scene_range(uint32_t t_ms, void *context) {
  Scene *s = (Scene *)context;
  (void)t_ms;
  const int index = s->readings++;
  if (!s->target) { return -1; }
  if (s->spike_at >= 0 && index >= s->spike_at && index < s->spike_at + s->spike_len) { return s->spike_mm; }
  int mm = (int)(s->range_mm + 0.5) + s->rng.uniform(s->noise_mm);
  return mm < 1 ? 1 : mm;
}

// The controller's task loop: poll the sensor every 2 ms, feed the tracker and
// the guard, and record every brake. Mirrors guard_task() of the sketch.
struct Rig {
  FakeVl53l0x dev;
  op::Vl53l0x sensor;
  op::RangeTracker ranges;
  op::Guard guard;
  Scene scene;
  std::vector<uint32_t> brakes;      // times of the brake commands
  std::vector<double> brake_range;   // true range at each brake
  uint32_t last_host_ms;
  uint32_t ranging_since;
  // The aircraft after the first brake, as its rc response was measured in flight
  // (track-02/04/05): nothing for delay_ms, then the speed decays with lag_ms.
  bool brake_stops_aircraft;
  uint32_t delay_ms, lag_ms;
  uint32_t first_brake_ms;
  FILE *log;                         // one line per scripted host reading

  Rig() : sensor(&dev, &dev), last_host_ms(0), ranging_since(0), brake_stops_aircraft(false),
          delay_ms(250), lag_ms(450), first_brake_ms(0), log(NULL) {
    dev.range_fn = scene_range;
    dev.range_context = &scene;
  }
  bool boot(uint32_t budget_us = 20000) {
    const bool ok = sensor.begin(budget_us) && sensor.start();
    ranging_since = dev.now;
    last_host_ms = dev.now;
    return ok;
  }
  void run(uint32_t ms) {
    for (uint32_t elapsed = 0; elapsed < ms; elapsed += 2) {
      // physics for 2 ms
      if (brake_stops_aircraft && !brakes.empty() && dev.now - first_brake_ms >= delay_ms) {
        scene.speed_mm_s *= 1.0 - 2.0 / lag_ms;          // first-order lag, 2 ms step
        if (scene.speed_mm_s < 1.0) { scene.speed_mm_s = 0; }
      }
      scene.range_mm -= scene.speed_mm_s * 0.002;
      dev.advance(2);
      const uint32_t now = dev.now;
      bool brake = false;
      op::RangeFrame frame;
      if (sensor.poll(&frame) == op::Vl53l0x::kSample) {
        ranges.push(now, frame.mm, frame.valid());
        brake = guard.on_sample(now, ranges);
        if (log) {
          uint16_t median = 0;
          ranges.median(now, 3, 100, &median);
          fprintf(log, "%u,%.1f,%u,%u,%d,%d\n", (unsigned)now, scene.range_mm, (unsigned)frame.mm,
                  (unsigned)median, (int)guard.state(), brake ? 1 : 0);
        }
      }
      const uint32_t newest = ranges.empty() ? ranging_since : ranges.last_ms();
      brake = guard.on_tick(now, newest, last_host_ms) || brake;
      if (brake) {
        if (brakes.empty()) { first_brake_ms = now; }
        brakes.push_back(now);
        brake_range.push_back(scene.range_mm);
      }
    }
  }
};

// ============================ driver ==========================================
TEST(driver_initialises_and_sets_the_budget) {
  FakeVl53l0x dev;
  op::Vl53l0x sensor(&dev, &dev);
  CHECK(sensor.begin(20000));
  const size_t init_writes = dev.writes.size();
  CHECK_EQ(sensor.error(), op::Vl53l0x::kOk);
  CHECK_EQ(sensor.bus_errors(), 0);
  CHECK_EQ(sensor.budget_us(), 20000);
  // Hand calculation for the tuned device (pre-range 14 PCLK, final 10 PCLK, MSRC 38
  // and pre-range 151 macro clocks, sequence DSS + pre-range + final): the other
  // steps use 17 579 us, which leaves 2 421 us = 63 macro clocks; plus 151 is 214,
  // stored as 0x00D5.
  CHECK_EQ((dev.peek(0, 0x71) << 8) | dev.peek(0, 0x72), 0x00D5);
  CHECK_EQ(dev.peek(0, 0x01), 0xE8);                       // sequence config
  CHECK_EQ((dev.peek(0, 0x44) << 8) | dev.peek(0, 0x45), 32);   // 0.25 MCPS limit
  CHECK_EQ(dev.peek(0, 0x0A), 0x04);                       // interrupt on new sample
  CHECK_EQ(dev.peek(0, 0x84) & 0x10, 0);                   // active low
  CHECK_EQ(dev.peek(0, 0x89) & 0x01, 1);                   // 2.8 V I/O
  // Five aperture SPADs from number 12 on: bits 12-16 of the map.
  CHECK_EQ(dev.peek(0, 0xB0), 0x00);
  CHECK_EQ(dev.peek(0, 0xB1), 0xF0);
  CHECK_EQ(dev.peek(0, 0xB2), 0x01);
  CHECK_EQ(dev.peek(0, 0xB3), 0x00);
  // The stock budget gives the stock register value.
  CHECK(sensor.set_timing_budget(200000));
  CHECK_EQ((dev.peek(0, 0x71) << 8) | dev.peek(0, 0x72), 0x059A);
  CHECK_NEAR(sensor.timing_budget(), 200000, 400);

  // The trace of register writes, for check_against_reference.py.
  FILE *f = fopen("init_trace.txt", "w");
  if (f) {
    for (size_t i = 0; i < init_writes; i++) {
      fprintf(f, "%u 0x%02X 0x%02X\n", dev.writes[i].page, dev.writes[i].reg, dev.writes[i].value);
    }
    fclose(f);
  }
  CHECK(f != NULL);
}

TEST(driver_timeout_codec) {
  CHECK_EQ(op::Vl53l0x::decode_timeout(0x0096), 151);
  CHECK_EQ(op::Vl53l0x::decode_timeout(0x01FE), 509);
  CHECK_EQ(op::Vl53l0x::encode_timeout(214), 0x00D5);
  CHECK_EQ(op::Vl53l0x::encode_timeout(0), 0);
  for (uint32_t m = 1; m < 60000; m += 7) {       // encode loses at most the shifted-out bits
    const uint16_t back = op::Vl53l0x::decode_timeout(op::Vl53l0x::encode_timeout(m));
    CHECK(back <= m && m - back < (m / 128) + 1);
  }
  CHECK_EQ(op::Vl53l0x::macro_period_ns(14), 53384);
  CHECK_EQ(op::Vl53l0x::macro_period_ns(10), 38131);
  CHECK_EQ(op::Vl53l0x::mclks_to_us(151, 14), 8061);
  CHECK_EQ(op::Vl53l0x::us_to_mclks(2421, 10), 63);
}

TEST(driver_reports_why_initialisation_failed) {
  { FakeVl53l0x dev; dev.present = false; op::Vl53l0x s(&dev, &dev);
    CHECK(!s.begin(20000)); CHECK_EQ(s.error(), op::Vl53l0x::kBusError); }
  { FakeVl53l0x dev; dev.poke(0, 0xC0, 0xAA); op::Vl53l0x s(&dev, &dev);
    CHECK(!s.begin(20000)); CHECK_EQ(s.error(), op::Vl53l0x::kNoDevice); }
  { FakeVl53l0x dev; dev.spad_never_ready = true; op::Vl53l0x s(&dev, &dev);
    const uint32_t t0 = dev.now;
    CHECK(!s.begin(20000, 200)); CHECK_EQ(s.error(), op::Vl53l0x::kSpadTimeout);
    CHECK(dev.now - t0 < 400); }                    // gives up, does not hang
  { FakeVl53l0x dev; dev.calibration_never_done = true; op::Vl53l0x s(&dev, &dev);
    const uint32_t t0 = dev.now;
    CHECK(!s.begin(20000, 200)); CHECK_EQ(s.error(), op::Vl53l0x::kCalibrationTimeout);
    CHECK(dev.now - t0 < 400); }
  { FakeVl53l0x dev; op::Vl53l0x s(&dev, &dev);
    CHECK(!s.begin(15000)); CHECK_EQ(s.error(), op::Vl53l0x::kBudgetTooShort); }
}

TEST(driver_poll_returns_each_reading_once_and_never_waits) {
  Rig rig;
  rig.scene.range_mm = 532;
  CHECK(rig.boot());
  int samples = 0, empty = 0;
  uint32_t worst = 0;
  for (int i = 0; i < 1000; i++) {                 // 2 s at the task's 2 ms
    rig.dev.advance(2);
    const uint32_t before = rig.dev.transactions, t0 = rig.dev.now;
    op::RangeFrame frame;
    const op::Vl53l0x::Poll p = rig.sensor.poll(&frame);
    const uint32_t used = rig.dev.transactions - before;
    if (used > worst) { worst = used; }
    CHECK_EQ(rig.dev.now, t0);                     // no waiting inside poll
    if (p == op::Vl53l0x::kSample) {
      samples++;
      CHECK_EQ(frame.mm, 532);
      CHECK_EQ(frame.status, op::kStatusRangeComplete);
      CHECK(frame.valid());
      CHECK_EQ(frame.signal_fp97, 0x0200);         // 4.0 MCPS
      CHECK_EQ(frame.spads_fp88, 0x2000);
    } else {
      empty++;
      CHECK_EQ(used, 1);                           // one read when nothing is ready
    }
  }
  CHECK_EQ(samples, (int)rig.dev.produced);        // none lost, none twice
  CHECK_EQ(rig.dev.overwritten, 0);
  CHECK_NEAR(samples, 2000 / 21, 2);               // about 47 readings a second
  CHECK_EQ(worst, 3);
  CHECK(empty > 800);
}

TEST(driver_tells_no_target_and_errors_from_a_range) {
  Rig rig;
  CHECK(rig.boot());
  op::RangeFrame frame;
  rig.scene.target = false;
  rig.dev.advance(25);
  CHECK_EQ(rig.sensor.poll(&frame), op::Vl53l0x::kSample);
  CHECK_EQ(frame.status, op::kStatusNoTarget);
  CHECK_EQ(frame.mm, 8190);
  CHECK(!frame.valid());
  // The device can also write 8190 with "range complete": still not a range.
  rig.dev.forced_status = op::kStatusRangeComplete;
  rig.dev.advance(25);
  CHECK_EQ(rig.sensor.poll(&frame), op::Vl53l0x::kSample);
  CHECK(!frame.valid());
  rig.scene.target = true;
  rig.scene.range_mm = 400;
  rig.dev.forced_status = op::kStatusPhase;
  rig.dev.advance(25);
  CHECK_EQ(rig.sensor.poll(&frame), op::Vl53l0x::kSample);
  CHECK(!frame.valid());
  CHECK(!frame.hardware_error());
  rig.dev.forced_status = op::kStatusVcselWatchdog;
  rig.dev.advance(25);
  CHECK_EQ(rig.sensor.poll(&frame), op::Vl53l0x::kSample);
  CHECK(!frame.valid());
  CHECK(frame.hardware_error());
  // A bus failure is reported and counted; the next poll works again.
  rig.dev.forced_status = -1;
  rig.dev.fail_bus = true;
  rig.dev.advance(25);
  CHECK_EQ(rig.sensor.poll(&frame), op::Vl53l0x::kPollBusError);
  CHECK_EQ(rig.sensor.bus_errors(), 1);
  rig.dev.fail_bus = false;
  CHECK_EQ(rig.sensor.poll(&frame), op::Vl53l0x::kSample);
  CHECK(frame.valid());
}

// ============================ filter ==========================================
TEST(median_drops_a_single_outlier) {
  op::RangeTracker r;
  uint16_t mm = 0;
  CHECK(!r.median(0, 3, 100, &mm));
  r.push(100, 500, true); r.push(120, 90, true); r.push(140, 504, true);
  CHECK(r.median(140, 3, 100, &mm)); CHECK_EQ(mm, 500);
  r.push(160, 0, false);                               // invalid readings are skipped
  CHECK(r.median(160, 3, 100, &mm)); CHECK_EQ(mm, 297);    // (90 + 504) / 2
  CHECK(r.median(160, 16, 200, &mm)); CHECK_EQ(mm, 500);
  CHECK(!r.median(400, 3, 100, &mm));                  // too old
  CHECK_EQ(r.sequence(), 4);
  CHECK_EQ(r.period_ms(), 20);
}

TEST(closing_speed_from_a_ramp) {
  op::RangeTracker r;
  int32_t v = 0;
  Lcg rng(7);
  uint32_t t = 5000;
  double range = 900;
  CHECK(!r.closing_speed(t, 160, &v));
  for (int i = 0; i < 30; i++) {                       // 300 mm/s towards the wall
    r.push(t, (uint16_t)(range + rng.uniform(4)), true);
    t += 21; range -= 0.3 * 21;
  }
  CHECK(r.closing_speed(t - 21, 160, &v));
  CHECK_NEAR(v, 300, 60);
  for (int i = 0; i < 30; i++) {                       // then away at 200 mm/s
    r.push(t, (uint16_t)(range + rng.uniform(4)), true);
    t += 21; range += 0.2 * 21;
  }
  CHECK(r.closing_speed(t - 21, 160, &v));
  CHECK_NEAR(v, -200, 60);
  op::RangeTracker two;
  two.push(10, 500, true); two.push(31, 495, true);
  CHECK(!two.closing_speed(31, 160, &v));              // two readings are not a speed
}

// ============================ guard ===========================================
static op::GuardConfig config(uint16_t stop, uint16_t clear, uint16_t look, uint16_t wd) {
  op::GuardConfig c;
  c.stop_mm = stop; c.clear_mm = clear; c.lookahead_ms = look; c.watchdog_ms = wd;
  return c;
}

TEST(guard_config_is_checked) {
  op::Guard g;
  CHECK(g.arm(config(350, 450, 300, 0), 0));
  CHECK(!g.arm(config(100, 450, 300, 0), 0));          // stop too short
  CHECK(!g.arm(config(350, 350, 300, 0), 0));          // no hysteresis
  CHECK(!g.arm(config(350, 450, 2000, 0), 0));
  CHECK(!g.arm(config(350, 450, 300, 100), 0));        // watchdog shorter than a look
  CHECK(g.arm(config(350, 450, 300, 1000), 0));
}

TEST(guard_brakes_before_the_stop_distance_when_closing) {
  // 0.3 m/s towards a wall from 1.2 m with the default limits: the 0.7 s look-ahead
  // puts the brake 21 cm before the stop distance, which is what the aircraft
  // needs to stop (0.25 s delay and 0.45 s lag).
  Rig rig;
  rig.scene.range_mm = 1200; rig.scene.speed_mm_s = 300; rig.scene.noise_mm = 6;
  CHECK(rig.boot());
  CHECK(rig.guard.arm(op::GuardConfig(), rig.dev.now));     // 300, 400, 700
  rig.brake_stops_aircraft = true;
  rig.run(5000);
  CHECK(rig.brakes.size() >= 1);
  if (!rig.brakes.empty()) {
    CHECK_NEAR(rig.brake_range[0], 510, 45);           // 300 + 0.7 s x 300 mm/s
  }
  CHECK_EQ(rig.guard.state(), op::kTripped);
  CHECK_EQ(rig.guard.cause(), op::kCauseRange);
  CHECK_EQ(rig.guard.trips(), 1);
  CHECK_EQ(rig.guard.trial().range_trips, 1);
  CHECK_EQ(rig.guard.trial().first_ms, rig.first_brake_ms);
  CHECK(rig.brakes.size() <= 8);                       // repeated only while still closing
  CHECK(rig.scene.speed_mm_s < 5);
  CHECK_NEAR(rig.scene.range_mm, 300, 45);             // stopped at the stop distance
  printf("    host model, closing 0.30 m/s: brake at %.0f mm model range, %u brake command(s), "
         "stopped at %.0f mm\n", rig.brake_range.empty() ? -1. : rig.brake_range[0],
         (unsigned)rig.brakes.size(), rig.scene.range_mm);
  const uint16_t first_mm = rig.guard.trial().first_mm;
  rig.guard.acknowledge();
  rig.scene.range_mm = 250;  // second obstacle, below the threshold even at rest
  rig.run(160);
  CHECK_EQ(rig.guard.trial().range_trips, 2);
  CHECK_EQ(rig.guard.trial().first_ms, rig.first_brake_ms);
  CHECK_EQ(rig.guard.trial().first_mm, first_mm);
  CHECK(rig.guard.arm(op::GuardConfig(), rig.dev.now));
  CHECK_EQ(rig.guard.trial().range_trips, 0);
  CHECK_EQ(rig.guard.trial().first_mm, 0);
}

TEST(guard_reacts_within_three_readings) {
  // A wall appears at 300 mm in front of a hovering aircraft (a door, a person).
  Rig rig;
  rig.scene.range_mm = 900; rig.scene.noise_mm = 5;
  CHECK(rig.boot());
  CHECK(rig.guard.arm(config(350, 450, 300, 0), rig.dev.now));
  rig.run(1000);
  CHECK_EQ(rig.brakes.size(), 0);
  const uint32_t appeared = rig.dev.now;
  rig.scene.range_mm = 300;
  rig.run(500);
  CHECK(rig.brakes.size() >= 1);
  if (!rig.brakes.empty()) {
    const uint32_t latency = rig.brakes[0] - appeared;
    CHECK(latency <= 3 * rig.dev.period_ms + 2);       // median of 3, then 2 to confirm
    printf("    obstacle to brake command: %u ms (reading period %u ms)\n",
           (unsigned)latency, (unsigned)rig.dev.period_ms);
  }
}

TEST(guard_creeping_approach_trips_at_the_stop_distance) {
  Rig rig;
  rig.scene.range_mm = 600; rig.scene.speed_mm_s = 50; rig.scene.noise_mm = 4;
  CHECK(rig.boot());
  CHECK(rig.guard.arm(config(350, 450, 300, 0), rig.dev.now));
  rig.brake_stops_aircraft = true;
  rig.run(8000);
  CHECK(rig.brakes.size() >= 1);
  if (!rig.brakes.empty()) { CHECK_NEAR(rig.brake_range[0], 365, 30); }
}

TEST(guard_does_not_trip_at_the_stand_off) {
  // Two minutes at the 0.50 m stand-off with noise and a slow 3 cm sway.
  Rig rig;
  rig.scene.noise_mm = 10;
  CHECK(rig.boot());
  CHECK(rig.guard.arm(config(350, 450, 300, 0), rig.dev.now));
  static const int sway[8] = {0, 21, 30, 21, 0, -21, -30, -21};
  for (int i = 0; i < 480; i++) {                      // 0.25 s steps, 2 s period
    rig.scene.range_mm = 500 + sway[i % 8];
    rig.run(250);
  }
  CHECK_EQ(rig.brakes.size(), 0);
  CHECK_EQ(rig.guard.trips(), 0);
  CHECK_EQ(rig.guard.state(), op::kArmed);
}

TEST(guard_one_bad_reading_does_not_trip_two_do) {
  Rig rig;
  rig.scene.range_mm = 800;
  CHECK(rig.boot());
  CHECK(rig.guard.arm(config(350, 450, 300, 0), rig.dev.now));
  rig.run(500);
  rig.scene.spike_at = rig.scene.readings + 5; rig.scene.spike_len = 1; rig.scene.spike_mm = 60;
  rig.run(1000);
  CHECK_EQ(rig.brakes.size(), 0);
  rig.scene.spike_at = rig.scene.readings + 5; rig.scene.spike_len = 3; rig.scene.spike_mm = 60;
  rig.run(1000);
  CHECK_EQ(rig.guard.trips(), 1);                      // something was there for 60 ms
}

TEST(guard_ignores_empty_space) {
  Rig rig;
  rig.scene.target = false;
  CHECK(rig.boot());
  CHECK(rig.guard.arm(config(350, 450, 300, 0), rig.dev.now));
  rig.run(5000);
  CHECK_EQ(rig.brakes.size(), 0);
  CHECK_EQ(rig.guard.state(), op::kArmed);             // out of range is not a fault
}

TEST(guard_release_needs_clear_readings_or_the_laptop) {
  Rig rig;
  rig.scene.range_mm = 300; rig.scene.noise_mm = 8;
  CHECK(rig.boot());
  CHECK(rig.guard.arm(config(350, 450, 300, 0), rig.dev.now));
  rig.run(300);
  CHECK_EQ(rig.guard.state(), op::kTripped);
  const size_t first = rig.brakes.size();
  rig.run(2000);                                       // inside and still, with noise: no more brakes
  CHECK_EQ(rig.brakes.size(), first);
  rig.scene.range_mm = 420;                            // between stop and clear: still tripped
  rig.run(1500);
  CHECK_EQ(rig.guard.state(), op::kTripped);
  rig.scene.target = false;                            // turned away: nothing seen is not clear
  rig.run(1500);
  CHECK_EQ(rig.guard.state(), op::kTripped);
  rig.scene.target = true; rig.scene.range_mm = 500;
  rig.run(300);
  CHECK_EQ(rig.guard.state(), op::kTripped);           // not yet 0.5 s
  rig.run(400);
  CHECK_EQ(rig.guard.state(), op::kArmed);
  CHECK_EQ(rig.guard.trips(), 1);                      // the count survives the release
  rig.scene.range_mm = 300;
  rig.run(300);
  CHECK_EQ(rig.guard.state(), op::kTripped);
  rig.guard.acknowledge();
  CHECK_EQ(rig.guard.state(), op::kArmed);
}

TEST(guard_brakes_again_while_still_closing) {
  // The laptop keeps commanding forward after the trip: the brake is repeated.
  Rig rig;
  rig.scene.range_mm = 700; rig.scene.speed_mm_s = 200; rig.scene.noise_mm = 3;
  CHECK(rig.boot());
  CHECK(rig.guard.arm(config(350, 450, 300, 0), rig.dev.now));
  rig.run(2600);                                       // ends near 180 mm, never slowed
  CHECK(rig.brakes.size() >= 4);
  for (size_t i = 1; i < rig.brakes.size(); i++) {
    CHECK(rig.brakes[i] - rig.brakes[i - 1] >= 100);   // at most ten a second
  }
}

TEST(guard_sensor_fault_brakes_once_and_recovers) {
  Rig rig;
  rig.scene.range_mm = 800;
  CHECK(rig.boot());
  CHECK(rig.guard.arm(config(350, 450, 300, 0), rig.dev.now));
  rig.run(1000);
  rig.dev.frozen = true;                               // the sensor stops producing readings
  const uint32_t froze = rig.dev.now;
  rig.run(2000);
  CHECK_EQ(rig.guard.state(), op::kFault);
  CHECK_EQ(rig.guard.cause(), op::kCauseSensor);
  CHECK_EQ(rig.brakes.size(), 1);
  if (!rig.brakes.empty()) { CHECK(rig.brakes[0] - froze <= 250 + 21 + 4); }
  rig.dev.frozen = false;
  rig.run(500);
  CHECK_EQ(rig.guard.state(), op::kArmed);
  CHECK_EQ(rig.brakes.size(), 1);
}

TEST(guard_bus_failure_is_a_fault) {
  Rig rig;
  rig.scene.range_mm = 800;
  CHECK(rig.boot());
  CHECK(rig.guard.arm(config(350, 450, 300, 0), rig.dev.now));
  rig.run(500);
  rig.dev.fail_bus = true;                             // module unplugged
  rig.run(1000);
  CHECK_EQ(rig.guard.state(), op::kFault);
  CHECK_EQ(rig.brakes.size(), 1);
  CHECK(rig.sensor.bus_errors() > 100);
}

TEST(guard_watchdog_brakes_when_the_laptop_is_silent) {
  Rig rig;
  rig.scene.range_mm = 900;
  CHECK(rig.boot());
  CHECK(rig.guard.arm(config(350, 450, 300, 1000), rig.dev.now));
  for (int i = 0; i < 30; i++) { rig.last_host_ms = rig.dev.now; rig.run(100); }   // polled at 10 Hz
  CHECK_EQ(rig.brakes.size(), 0);
  const uint32_t silent_from = rig.last_host_ms;
  rig.run(3500);
  CHECK_EQ(rig.brakes.size(), 3);                      // at 1.0, 2.0 and 3.0 s of silence
  if (!rig.brakes.empty()) { CHECK_NEAR(rig.brakes[0] - silent_from, 1000, 6); }
  CHECK_EQ(rig.guard.cause(), op::kCauseWatchdog);
  CHECK_EQ(rig.guard.trips(), 1);
  rig.last_host_ms = rig.dev.now;
  rig.run(500);
  CHECK_EQ(rig.brakes.size(), 3);
}

TEST(guard_disarmed_never_brakes) {
  Rig rig;
  rig.scene.range_mm = 200;
  CHECK(rig.boot());
  rig.run(1000);
  CHECK_EQ(rig.brakes.size(), 0);
  CHECK(rig.guard.arm(config(350, 450, 300, 0), rig.dev.now));
  rig.run(200);
  CHECK(rig.brakes.size() >= 1);
  rig.guard.disarm();
  const size_t n = rig.brakes.size();
  rig.dev.frozen = true;
  rig.run(1000);
  CHECK_EQ(rig.brakes.size(), n);
  CHECK_EQ(rig.guard.state(), op::kDisarmed);
}

// ============================ display =========================================
static int lit(const uint8_t f[128], int row, int *blue = NULL, int *red = NULL) {
  int n = 0, b = 0, r = 0;
  for (int c = 0; c < 8; c++) {
    const uint8_t pb = f[2 * (8 * row + c)], pr = f[2 * (8 * row + c) + 1];
    if (pb || pr) { n++; }
    if (pb) { b++; }
    if (pr) { r++; }
  }
  if (blue) { *blue = b; }
  if (red) { *red = r; }
  return n;
}

TEST(display_battery_and_range_rows) {
  CHECK_EQ(op::battery_lights(-1), 0);
  CHECK_EQ(op::battery_lights(0), 0);
  CHECK_EQ(op::battery_lights(1), 1);
  CHECK_EQ(op::battery_lights(12), 1);
  CHECK_EQ(op::battery_lights(13), 2);
  CHECK_EQ(op::battery_lights(50), 4);
  CHECK_EQ(op::battery_lights(88), 8);
  CHECK_EQ(op::battery_lights(100), 8);
  CHECK_EQ(op::range_lights(false, 500), 0);
  CHECK_EQ(op::range_lights(true, 1200), 0);
  CHECK_EQ(op::range_lights(true, 1199), 1);
  CHECK_EQ(op::range_lights(true, 700), 4);
  CHECK_EQ(op::range_lights(true, 350), 6);
  CHECK_EQ(op::range_lights(true, 200), 8);

  op::DisplayInput in;
  memset(&in, 0, sizeof(in));
  in.glyph = op::kGlyphTrack; in.step = 3; in.battery_pct = 62; in.range_valid = true;
  in.range_mm = 500; in.guard_state = op::kArmed; in.host_alive = true; in.blink_on = true;
  uint8_t f[128];
  op::compose_display(in, f);
  int blue = 0, red = 0;
  CHECK_EQ(lit(f, 7, &blue, &red), 5); CHECK_EQ(blue, 5); CHECK_EQ(red, 0);     // 62 % blue
  CHECK_EQ(lit(f, 6, &blue, &red), 5); CHECK_EQ(red, 5); CHECK_EQ(blue, 0);     // 0.50 m red
  CHECK_EQ(lit(f, 5), 3);
  CHECK_EQ(lit(f, 0, &blue, &red), 6); CHECK_EQ(red, 0);    // top bar of T plus the link light
  CHECK_EQ(lit(f, 1), 1); CHECK_EQ(lit(f, 4), 1);
  in.battery_pct = 22;
  op::compose_display(in, f);
  CHECK_EQ(lit(f, 7, &blue, &red), 2); CHECK_EQ(blue, 2); CHECK_EQ(red, 2);     // purple
  in.battery_pct = 9; in.blink_on = false;
  op::compose_display(in, f);
  CHECK_EQ(lit(f, 7, &blue, &red), 0);                                          // flashing off
  in.blink_on = true;
  op::compose_display(in, f);
  CHECK_EQ(lit(f, 7, &blue, &red), 1); CHECK_EQ(red, 1); CHECK_EQ(blue, 0);
}

TEST(display_guard_states_take_over_the_glyph) {
  op::DisplayInput in;
  memset(&in, 0, sizeof(in));
  in.glyph = op::kGlyphApproach; in.battery_pct = 80; in.blink_on = true;
  uint8_t f[128];
  int blue = 0, red = 0, total = 0;
  in.guard_state = op::kDisarmed;                      // purple A
  op::compose_display(in, f);
  for (int r = 0; r < 5; r++) { total += lit(f, r, &blue, &red); CHECK_EQ(blue, red); }
  CHECK_EQ(total, 3 + 2 + 5 + 2 + 2);
  in.guard_state = op::kArmed;                         // blue A
  op::compose_display(in, f);
  for (int r = 0; r < 5; r++) { lit(f, r, &blue, &red); CHECK_EQ(red, 0); CHECK(blue > 0); }
  in.guard_state = op::kTripped;                       // red ! that flashes
  op::compose_display(in, f);
  total = 0;
  for (int r = 0; r < 5; r++) { total += lit(f, r, &blue, &red); CHECK_EQ(blue, 0); }
  CHECK_EQ(total, 4);
  in.blink_on = false;
  op::compose_display(in, f);
  total = 0;
  for (int r = 0; r < 5; r++) { total += lit(f, r); }
  CHECK_EQ(total, 0);
  CHECK_EQ(lit(f, 7), 7);                              // the battery row stays
  in.guard_state = op::kFault; in.glyph = 200;         // red ?, and a bad glyph code is safe
  op::compose_display(in, f);
  total = 0;
  for (int r = 0; r < 5; r++) { total += lit(f, r, &blue, &red); CHECK_EQ(blue, 0); }
  CHECK_EQ(total, 3 + 2 + 2 + 0 + 1);
  for (int g = 0; g <= 10; g++) {                      // every glyph stays in its 5 x 5 box
    const uint8_t *rows = op::glyph_rows((uint8_t)g);
    for (int r = 0; r < 5; r++) { CHECK(rows[r] < 0x20); }
  }
}

// ============================ protocol ========================================
static bool parse(const char *line, op::HostCommand *out) {
  char buffer[128];
  strncpy(buffer, line, sizeof(buffer) - 1);
  buffer[sizeof(buffer) - 1] = '\0';
  char *argv[15];
  int argc = 0;
  for (char *t = strtok(buffer, " "); t && argc < 15; t = strtok(NULL, " ")) { argv[argc++] = t; }
  return op::parse_host_command(argc, (const char *const *)argv, out);
}

TEST(protocol_commands) {
  op::HostCommand c;
  CHECK(parse("DIY trip?", &c)); CHECK_EQ(c.verb, op::kVerbTrip);
  CHECK(!parse("DIY trip? x", &c));
  CHECK(parse("DIY g?", &c)); CHECK_EQ(c.verb, op::kVerbStatus);
  CHECK(parse("DIY dbg?", &c)); CHECK_EQ(c.verb, op::kVerbDebug);
  CHECK(parse("DIY off", &c)); CHECK_EQ(c.verb, op::kVerbOff);
  CHECK(parse("DIY ack", &c)); CHECK_EQ(c.verb, op::kVerbAck);
  CHECK(parse("DIY arm 350 450 300 0", &c)); CHECK_EQ(c.verb, op::kVerbArm);
  CHECK_EQ(c.stop_mm, 350); CHECK_EQ(c.clear_mm, 450); CHECK_EQ(c.lookahead_ms, 300); CHECK_EQ(c.watchdog_ms, 0);
  CHECK(parse("DIY arm 300 400 0 1000", &c)); CHECK_EQ(c.watchdog_ms, 1000);
  CHECK(parse("DIY st 6 2", &c)); CHECK_EQ(c.verb, op::kVerbState); CHECK_EQ(c.glyph, 6); CHECK_EQ(c.step, 2);
  CHECK(parse("DIY st 3", &c)); CHECK_EQ(c.step, 0);
  CHECK(!parse("DIY", &c));
  CHECK(!parse("DIY takeoff", &c));                    // no flight verbs exist here
  CHECK(!parse("DIY arm 350 450 300", &c));
  CHECK(!parse("DIY arm 100 450 300 0", &c));
  CHECK(!parse("DIY arm 450 350 300 0", &c));
  CHECK(!parse("DIY arm 350 450 300 50", &c));
  CHECK(!parse("DIY arm 350 450 -1 0", &c));
  CHECK(!parse("DIY arm 3e2 450 300 0", &c));
  CHECK(!parse("DIY arm 999999999 450 300 0", &c));
  CHECK(!parse("DIY st 9", &c));
  CHECK(!parse("DIY st 3 9", &c));
  CHECK(!parse("DIY g? 1", &c));
  CHECK(!parse("tof?", &c));
}

TEST(protocol_replies) {
  // The same lines are parsed in tests/test_onboard_guard.py.
  char line[96];
  const op::Trial t = {100, 800, 497, 2, 0};
  op::format_trip(line, sizeof(line), 1000, 47, t);
  CHECK(!strcmp(line, "opt 1000 47 100 800 497 2 0"));
  op::StatusReport r;
  r.sequence = 1234; r.age_ms = 12; r.range_mm = 532; r.range_valid = true; r.state = op::kArmed;
  r.cause = op::kCauseNone; r.trips = 0; r.battery_pct = 87;
  op::format_status(line, sizeof(line), r);
  CHECK(!strcmp(line, "opg 1234 12 532 1 1 0 0 87"));
  r.sequence = 4000000000u; r.age_ms = 3; r.range_mm = 0; r.range_valid = false; r.state = op::kTripped;
  r.cause = op::kCauseRange; r.trips = 2; r.battery_pct = -1;
  op::format_status(line, sizeof(line), r);
  CHECK(!strcmp(line, "opg 4000000000 3 0 0 2 1 2 -1"));
  op::DebugReport d;
  d.budget_us = 20000; d.period_ms = 21; d.complete = 4410; d.other = 37; d.last_status = 11;
  d.signal_fp97 = 512; d.bus_errors = 0; d.init_error = 0;
  op::format_debug(line, sizeof(line), d);
  CHECK(!strcmp(line, "opd 20000 21 4410 37 11 512 0 0"));
  const char *ok[] = {"ETT", "87"};
  const char *bad[] = {"ETT", "ok"};
  const char *high[] = {"ETT", "180"};
  int16_t pct = 0;
  CHECK(op::parse_battery_reply(2, ok, &pct)); CHECK_EQ(pct, 87);
  CHECK(!op::parse_battery_reply(2, bad, &pct));
  CHECK(!op::parse_battery_reply(2, high, &pct));
}

// Host-only illustration of the approach and display. These scripted samples
// are independent of the board measurements summarized in Tables 5b and 5c.
static void write_host_examples() {
  Rig rig;
  rig.scene.range_mm = 900; rig.scene.speed_mm_s = 300; rig.scene.noise_mm = 6;
  rig.boot();
  rig.guard.arm(op::GuardConfig(), rig.dev.now);
  rig.brake_stops_aircraft = true;
  rig.log = fopen("host_guard_approach.csv", "w");
  if (rig.log) {
    fprintf(rig.log, "t_ms,model_mm,reading_mm,median_mm,state,brake\n");
    rig.run(4000);
    fclose(rig.log);
  }
  FILE *f = fopen("host_display_frames.txt", "w");
  if (!f) { return; }
  struct Case { const char *name; uint8_t glyph, step; int16_t battery; bool valid; uint16_t mm; uint8_t state; bool host; };
  const Case cases[] = {
    {"search, armed, 87 %", op::kGlyphSearch, 0, 87, false, 0, op::kArmed, true},
    {"approach step 4, 0.80 m", op::kGlyphApproach, 4, 71, true, 800, op::kArmed, true},
    {"tracking, 0.90 m, 24 %", op::kGlyphTrack, 0, 24, true, 900, op::kArmed, true},
    {"guard tripped at 0.29 m", op::kGlyphTrack, 0, 58, true, 290, op::kTripped, true},
    {"sensor fault, laptop silent", op::kGlyphApproach, 2, 9, false, 0, op::kFault, false},
  };
  for (size_t k = 0; k < sizeof(cases) / sizeof(cases[0]); k++) {
    op::DisplayInput in;
    memset(&in, 0, sizeof(in));
    in.glyph = cases[k].glyph; in.step = cases[k].step; in.battery_pct = cases[k].battery;
    in.range_valid = cases[k].valid; in.range_mm = cases[k].mm; in.guard_state = cases[k].state;
    in.host_alive = cases[k].host; in.blink_on = true;
    uint8_t frame[128];
    op::compose_display(in, frame);
    fprintf(f, "# %s\n", cases[k].name);
    for (int r = 0; r < 8; r++) {
      for (int c = 0; c < 8; c++) {
        const uint8_t blue = frame[2 * (8 * r + c)], red = frame[2 * (8 * r + c) + 1];
        fputc(blue && red ? 'p' : blue ? (blue < 128 ? 'c' : 'b') : red ? 'r' : '.', f);
      }
      fputc('\n', f);
    }
  }
  fclose(f);
}

int main() {
  void (*tests[])() = {
    run_driver_initialises_and_sets_the_budget, run_driver_timeout_codec,
    run_driver_reports_why_initialisation_failed,
    run_driver_poll_returns_each_reading_once_and_never_waits,
    run_driver_tells_no_target_and_errors_from_a_range,
    run_median_drops_a_single_outlier, run_closing_speed_from_a_ramp,
    run_guard_config_is_checked, run_guard_brakes_before_the_stop_distance_when_closing,
    run_guard_reacts_within_three_readings, run_guard_creeping_approach_trips_at_the_stop_distance,
    run_guard_does_not_trip_at_the_stand_off, run_guard_one_bad_reading_does_not_trip_two_do,
    run_guard_ignores_empty_space, run_guard_release_needs_clear_readings_or_the_laptop,
    run_guard_brakes_again_while_still_closing, run_guard_sensor_fault_brakes_once_and_recovers,
    run_guard_bus_failure_is_a_fault, run_guard_watchdog_brakes_when_the_laptop_is_silent,
    run_guard_disarmed_never_brakes, run_display_battery_and_range_rows,
    run_display_guard_states_take_over_the_glyph, run_protocol_commands, run_protocol_replies,
  };
  const int n = (int)(sizeof(tests) / sizeof(tests[0]));
  for (int i = 0; i < n; i++) {
    const int before = failures;
    tests[i]();
    printf("%s %s\n", failures == before ? "ok  " : "FAIL", current);
  }
  printf("%d tests, %d checks, %d failures\n", n, checks, failures);
  write_host_examples();
  return failures ? 1 : 0;
}

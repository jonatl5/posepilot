// objectPilot range guard: firmware for the RoboMaster TT open-source controller
// (ESP32-D2WD) with the ranging and LED-matrix module.
//
// What it does, all on the controller:
//   1. reads the forward VL53L0X with our own driver at a 20 ms timing budget,
//      about 45 readings a second instead of the stock 5;
//   2. brakes the aircraft itself ("rc 0 0 0 0", then "stop", over the UART to the
//      flight controller) when the range, predicted 0.70 s ahead, falls below the
//      0.30 m threshold twice, on sensor failure or, only if the optional
//      watchdog is enabled, on laptop silence. The guard boots disarmed.
//   3. shows the battery, the planner's state, the range and the guard's state on
//      the 8 x 8 LED matrix, and the guard's state on the top LED.
//
// The stock replies "tof <mm>" and "version <text>" are kept. The joystick,
// LED-effect and matrix-text commands of the stock sketch are not included.
//
// Build: Arduino IDE with DJI's "RMTT" board package and the RMTT_Libs library
// (matrix, top LED and command shell are used from it; RMTT_TOF is not).
// See ../README.md for the report's board measurements, flight observations,
// hardware-in-the-loop results and separate host regression suite.
#include <Arduino.h>
#include <Wire.h>
#include <RMTT_Libs.h>
#include <RMTT_Shell.h>

#include "op_vl53l0x.h"
#include "op_range_filter.h"
#include "op_guard.h"
#include "op_display.h"
#include "op_protocol.h"

#define OP_VERSION "objectpilot-guard-2"

static const uint32_t TIMING_BUDGET_US = 20000;  // sensor minimum; the stock sketch uses 200000
static const uint32_t UART_GAP_MS = 12;          // the flight controller splits commands by time
static const uint32_t BATTERY_PERIOD_MS = 5000;
static const uint32_t DISPLAY_PERIOD_MS = 100;
static const uint32_t HOST_ALIVE_MS = 1000;
static const uint32_t TOF_REPLY_WINDOW_MS = 200; // "tof?" answers with the median of this long

// ---- bus and clock for the driver -------------------------------------------
class WireBus : public op::I2CBus {
 public:
  bool write(uint8_t address, uint8_t reg, const uint8_t *src, uint8_t count) {
    RMTT_I2C_BUSY_LOCK();            // the matrix driver of RMTT_Libs uses this lock
    Wire.beginTransmission(address);
    Wire.write(reg);
    for (uint8_t i = 0; i < count; i++) { Wire.write(src[i]); }
    const bool ok = Wire.endTransmission() == 0;
    RMTT_I2C_BUSY_UNLOCK();
    return ok;
  }
  bool read(uint8_t address, uint8_t reg, uint8_t *dst, uint8_t count) {
    RMTT_I2C_BUSY_LOCK();
    Wire.beginTransmission(address);
    Wire.write(reg);
    bool ok = Wire.endTransmission() == 0;
    ok = ok && Wire.requestFrom(address, count) == count;
    for (uint8_t i = 0; i < count; i++) { dst[i] = ok ? (uint8_t)Wire.read() : 0; }
    RMTT_I2C_BUSY_UNLOCK();          // released on every path
    return ok;
  }
};

class ArduinoClock : public op::Clock {
 public:
  uint32_t ms() { return millis(); }
  void sleep_ms(uint32_t ms) { delay(ms); }
};

static WireBus wire_bus;
static ArduinoClock arduino_clock;
static op::Vl53l0x sensor(&wire_bus, &arduino_clock);

// ---- state shared by the guard task and the command callbacks ---------------
static SemaphoreHandle_t state_lock = NULL;   // held for microseconds
static SemaphoreHandle_t uart_lock = NULL;
static op::RangeTracker ranges;
static op::Guard guard;
static bool sensor_ok = false;
static uint32_t ranging_since_ms = 0;
static uint32_t last_host_ms = 0;
static bool host_heard = false;
static uint8_t planner_glyph = op::kGlyphIdle;
static uint8_t planner_step = 0;
static int16_t battery_pct = -1;
static uint32_t battery_asked_ms = 0;
static bool battery_pending = false;
static uint32_t count_complete = 0, count_other = 0;
static op::RangeFrame last_frame;
static uint32_t last_uart_ms = 0;

class Locked {
 public:
  Locked() { xSemaphoreTake(state_lock, portMAX_DELAY); }
  ~Locked() { xSemaphoreGive(state_lock); }
};

// One writer at a time, and never two messages closer than UART_GAP_MS: commands
// to the flight controller carry no terminator and would run together.
static void uart_write_locked(const char *text) {
  const uint32_t since = millis() - last_uart_ms;
  if (since < UART_GAP_MS) { delay(UART_GAP_MS - since); }
  Serial1.print(text);
  last_uart_ms = millis();
}

static void uart_send(const char *text) {
  xSemaphoreTake(uart_lock, portMAX_DELAY);
  uart_write_locked(text);
  xSemaphoreGive(uart_lock);
}

static void send_brake() {
  // Keep status replies from interleaving the two requests.
  xSemaphoreTake(uart_lock, portMAX_DELAY);
  uart_write_locked("[TELLO] rc 0 0 0 0");
  uart_write_locked("[TELLO] stop");
  xSemaphoreGive(uart_lock);
}

// ---- commands from the laptop and replies from the drone --------------------
static void note_host() {
  Locked lock;
  last_host_ms = millis();
  host_heard = true;
}

static void fill_status(op::StatusReport *r) {
  Locked lock;
  const uint32_t now = millis();
  uint16_t mm = 0;
  r->range_valid = ranges.median(now, op::RangeTracker::kCapacity, TOF_REPLY_WINDOW_MS, &mm);
  r->range_mm = r->range_valid ? mm : 0;
  r->sequence = ranges.sequence();
  r->age_ms = ranges.empty() ? 0xFFFF : (uint32_t)(now - ranges.last_ms());
  r->state = (uint8_t)guard.state();
  r->cause = (uint8_t)guard.cause();
  r->trips = guard.trips();
  r->battery_pct = battery_pct;
}

int tof_callback(int argc, char *argv[], char argv2[]) {
  note_host();
  op::StatusReport r;
  fill_status(&r);
  char line[24];
  snprintf(line, sizeof(line), "tof %u", r.range_valid ? (unsigned)r.range_mm : 8190u);
  uart_send(line);
  return 0;
}

int version_callback(int argc, char *argv[], char argv2[]) {
  note_host();
  uart_send("version " OP_VERSION);
  return 0;
}

int diy_callback(int argc, char *argv[], char argv2[]) {
  note_host();
  op::HostCommand command;
  if (!op::parse_host_command(argc, (const char *const *)argv, &command)) {
    uart_send("opg error");
    return 0;
  }
  char line[96];
  switch (command.verb) {
    case op::kVerbStatus: {
      op::StatusReport r;
      fill_status(&r);
      op::format_status(line, sizeof(line), r);
      uart_send(line);
      return 0;
    }
    case op::kVerbTrip: {
      {
        Locked lock;
        op::format_trip(line, sizeof(line), millis(), ranges.sequence(), guard.trial());
      }
      uart_send(line);
      return 0;
    }
    case op::kVerbDebug: {
      op::DebugReport d;
      {
        Locked lock;
        d.budget_us = sensor.budget_us();
        d.period_ms = ranges.period_ms();
        d.complete = count_complete;
        d.other = count_other;
        d.last_status = last_frame.status;
        d.signal_fp97 = last_frame.signal_fp97;
        d.bus_errors = sensor.bus_errors();
        d.init_error = (uint8_t)sensor.error();
      }
      op::format_debug(line, sizeof(line), d);
      uart_send(line);
      return 0;
    }
    case op::kVerbArm: {
      op::GuardConfig config;
      config.stop_mm = command.stop_mm;
      config.clear_mm = command.clear_mm;
      config.lookahead_ms = command.lookahead_ms;
      config.watchdog_ms = command.watchdog_ms;
      bool armed = false;
      {
        Locked lock;
        armed = sensor_ok && guard.arm(config, millis());
      }
      uart_send(armed ? "opg ok" : "opg error");
      return 0;
    }
    case op::kVerbOff: {
      { Locked lock; guard.disarm(); }
      uart_send("opg ok");
      return 0;
    }
    case op::kVerbAck: {
      { Locked lock; guard.acknowledge(); }
      uart_send("opg ok");
      return 0;
    }
    case op::kVerbState: {
      { Locked lock; planner_glyph = command.glyph; planner_step = command.step; }
      uart_send("opg ok");
      return 0;
    }
    default:
      uart_send("opg error");
      return 0;
  }
}

// "ETT ok", "ETT error" and "ETT <number>" are the drone's answers to what this
// controller sent. Only a number that follows our battery question is used.
int ett_callback(int argc, char *argv[], char argv2[]) {
  int16_t pct = 0;
  Locked lock;
  if (battery_pending && (uint32_t)(millis() - battery_asked_ms) < 1000 &&
      op::parse_battery_reply(argc, (const char *const *)argv, &pct)) {
    battery_pct = pct;
    battery_pending = false;
  }
  return 0;
}

int unknown_callback(int argc, char *argv[], char argv2[]) {
  return 0;
}

// ---- the guard task: the only user of the I2C bus ---------------------------
static void draw(uint32_t now) {
  static uint8_t shown[128];
  static bool first = true;
  uint8_t frame[128];
  op::DisplayInput in;
  uint8_t state = 0;
  {
    Locked lock;
    uint16_t mm = 0;
    in.range_valid = ranges.median(now, 3, 100, &mm);
    in.range_mm = mm;
    in.glyph = planner_glyph;
    in.step = planner_step;
    in.battery_pct = battery_pct;
    in.guard_state = state = (uint8_t)guard.state();
    in.host_alive = host_heard && (uint32_t)(now - last_host_ms) < HOST_ALIVE_MS;
  }
  in.blink_on = ((now / 200) % 2) == 0;
  op::compose_display(in, frame);
  if (first || memcmp(frame, shown, sizeof(frame)) != 0) {   // about 4 ms on the bus
    RMTT_Matrix::SetAllPWM(frame);
    memcpy(shown, frame, sizeof(frame));
    first = false;
  }
  // Top LED: off disarmed, green armed, red tripped, magenta sensor fault.
  if (state == op::kTripped) { RMTT_RGB::SetRGB(255, 0, 0); }
  else if (state == op::kFault) { RMTT_RGB::SetRGB(255, 0, 255); }
  else if (state == op::kArmed) { RMTT_RGB::SetRGB(0, 40, 0); }
  else { RMTT_RGB::SetRGB(0, 0, 0); }
}

void guard_task(void *arg) {
  uint32_t last_draw_ms = 0, last_battery_ms = 0;
  for (;;) {
    bool brake = false;
    op::RangeFrame frame;
    const bool ready = sensor_ok && sensor.poll(&frame) == op::Vl53l0x::kSample;
    uint32_t now;
    {
      Locked lock;
      now = millis();  // time of the guard decision after I2C, before UART or host polling
      if (ready) {
        ranges.push(now, frame.mm, frame.valid());
        last_frame = frame;
        if (frame.status == op::kStatusRangeComplete) { count_complete++; } else { count_other++; }
        brake = guard.on_sample(now, ranges);
      }
      const uint32_t newest = ranges.empty() ? ranging_since_ms : ranges.last_ms();
      brake = guard.on_tick(now, newest, last_host_ms) || brake;
    }
    if (brake) { send_brake(); }

    if ((uint32_t)(now - last_draw_ms) >= DISPLAY_PERIOD_MS) {
      last_draw_ms = now;
      if (sensor_ok) { draw(now); }
    }
    if ((uint32_t)(now - last_battery_ms) >= BATTERY_PERIOD_MS) {
      last_battery_ms = now;
      { Locked lock; battery_pending = true; battery_asked_ms = now; }
      uart_send("[TELLO] battery?");
    }
    delay(2);   // a new reading every 20 ms or so; the poll is one short read
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin(27, 26);                            // SDA, SCL of the expansion module
  Wire.setClock(400000);
  Serial1.begin(1000000, SERIAL_8N1, 23, 18);    // to the flight controller
  state_lock = xSemaphoreCreateMutex();
  uart_lock = xSemaphoreCreateMutex();

  RMTT_RGB::Init();
  RMTT_RGB::SetRGB(0, 0, 255);
  shell_cmd_init();

  sensor_ok = sensor.begin(TIMING_BUDGET_US) && sensor.start();
  ranging_since_ms = millis();
  Serial.printf("%s: sensor %s, budget %lu us, init error %d\r\n", OP_VERSION,
                sensor_ok ? "ok" : "FAILED", (unsigned long)sensor.budget_us(), (int)sensor.error());
  if (sensor_ok) {
    // The matrix is on the same module as the sensor.
    RMTT_Matrix::Init(127);
    RMTT_Matrix::SetLEDStatus(RMTT_MATRIX_CS, RMTT_MATRIX_SW, RMTT_MATRIX_LED_ON);
  }
  RMTT_RGB::SetRGB(0, 0, 0);

  cmd_register((char *)"tof?", tof_callback);
  cmd_register((char *)"version?", version_callback);
  cmd_register((char *)"DIY", diy_callback);
  cmd_register((char *)"ETT", ett_callback);
  cmd_unknown_handle_register(unknown_callback);

  // Above the Arduino loop task (priority 1), on the same core as in the stock sketch.
  xTaskCreateUniversal(guard_task, "op_guard", 4096, NULL, 3, NULL, 1);
}

void loop() {
  // Lines from the flight controller: the laptop's EXT commands and the drone's replies.
  while (Serial1.available()) {
    cmd_process(Serial1.read());
  }
  delay(1);
}

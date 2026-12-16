// USB-only ESP32 test sketch. No flight UART, sensor driver or motor commands.
// Build with objectpilot_guard on the include path. Preload the input so the
// host and USB serial timing do not set the sample cadence.
#include <Arduino.h>
#include <op_guard.h>

struct Input {
  uint32_t at_ms;
  uint16_t mm;
};

static const unsigned capacity = 4096;
static Input samples[capacity];
static unsigned count = 0;

static bool read_line(char *line, size_t size) {
  size_t n = Serial.readBytesUntil('\n', line, size - 1);
  line[n] = '\0';
  return n > 0 && n < size - 1;
}

static bool load_samples(unsigned n) {
  count = 0;
  if (n < 3 || n > capacity) { return false; }
  Serial.println("ready");
  char line[40];
  for (unsigned i = 0; i < n; ++i) {
    unsigned at, mm;
    if (!read_line(line, sizeof(line)) || sscanf(line, "%u %u", &at, &mm) != 2 ||
        at > 120000 || mm > 8192 || (i == 0 ? at != 0 : at <= samples[i-1].at_ms)) {
      return false;
    }
    samples[i].at_ms = at;
    samples[i].mm = mm;
  }
  count = n;
  return true;
}

static void run_trial(int onset) {
  op::Guard guard;
  op::RangeTracker ranges;
  unsigned fits = 0, requests = 0, index = 0, late = 0;
  uint32_t start = millis();
  guard.arm(op::GuardConfig(), 0);
  while (index < count) {
    const uint32_t now = millis() - start;
    bool request = false;
    const Input &sample = samples[index];
    if (now >= sample.at_ms) {
      const bool obstacle = onset >= 0 && now >= (uint32_t)onset && now < (uint32_t)onset + 500;
      const uint16_t mm = obstacle ? 250 : sample.mm;
      ranges.push(now, mm, mm > 0 && mm < 8190);
      if (now - sample.at_ms > late) { late = now - sample.at_ms; }
      request = guard.on_sample(now, ranges);
      int32_t speed;
      if (ranges.closing_speed(now, 160, &speed)) { ++fits; }
      ++index;
    }
    if (guard.on_tick(now, ranges.last_ms(), now) || request) { ++requests; }
    if (index < count) { delay(2); }
  }
  const op::Trial &t = guard.trial();
  Serial.printf("result %lu %u %u %u %u %lu %u %u %u\n",
                (unsigned long)ranges.last_ms(), count, fits, (unsigned)t.range_trips,
                (unsigned)t.other_trips, (unsigned long)t.first_ms, (unsigned)t.first_mm,
                requests, late);
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(3000);
}

void loop() {
  if (!Serial.available()) { delay(1); return; }
  char line[40];
  if (!read_line(line, sizeof(line))) { return; }
  unsigned n;
  int onset;
  if (!strcmp(line, "hello")) {
    Serial.println("guard-hil-1");
  } else if (sscanf(line, "load %u", &n) == 1) {
    Serial.println(load_samples(n) ? "loaded" : "error");
  } else if (sscanf(line, "run %d", &onset) == 1 && count &&
             (onset == -1 || (onset >= 0 && (uint32_t)onset <= 119500 &&
                              (uint32_t)onset + 500 <= samples[count-1].at_ms))) {
    run_trial(onset);
  } else {
    Serial.println("error");
  }
}

// The laptop's side of the guard: commands in, one-line replies out.
//
// The Tello SDK passes "EXT DIY <words>" from the laptop to the controller as the
// line "DIY <words>" (the stock sketch registers DIY for user commands), and
// sends back whatever the controller prints. These are our commands, not DJI's:
//
//   EXT DIY trip?                           first range request and per-arm counters
//   EXT DIY g?                              status, see format_status
//   EXT DIY arm <stop> <clear> <look> <wd>  arm the guard: stop and clear distance
//                                           in mm, look-ahead and laptop watchdog in
//                                           ms (watchdog 0 = off)
//   EXT DIY off                             disarm
//   EXT DIY ack                             the laptop has seen the trip
//   EXT DIY st <glyph> <step>               planner state for the display
//   EXT DIY dbg?                            sensor counters, see format_debug
//
// "EXT tof?" keeps its stock reply, "tof <mm>", so laptop code that predates the
// guard works unchanged.
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "op_guard.h"

namespace op {

enum HostVerb {
  kVerbNone = 0, kVerbStatus, kVerbArm, kVerbOff, kVerbAck, kVerbState, kVerbDebug, kVerbTrip
};

struct HostCommand {
  HostVerb verb;
  uint16_t stop_mm, clear_mm, lookahead_ms, watchdog_ms;   // arm
  uint8_t glyph, step;                                     // st
};

// A decimal number of at most five digits within [lo, hi].
inline bool parse_number(const char *text, long lo, long hi, long *out) {
  if (text == NULL || *text == '\0') { return false; }
  size_t n = strlen(text);
  if (n > 5) { return false; }
  for (size_t i = 0; i < n; i++) {
    if (text[i] < '0' || text[i] > '9') { return false; }
  }
  const long v = atol(text);
  if (v < lo || v > hi) { return false; }
  *out = v;
  return true;
}

// argv[0] is "DIY". False: not one of our commands, or a bad argument.
inline bool parse_host_command(int argc, const char *const argv[], HostCommand *out) {
  memset(out, 0, sizeof(*out));
  if (argc < 2 || strcmp(argv[0], "DIY") != 0) { return false; }
  const char *verb = argv[1];
  long a = 0, b = 0, c = 0, d = 0;
  if (!strcmp(verb, "g?") && argc == 2) { out->verb = kVerbStatus; return true; }
  if (!strcmp(verb, "trip?") && argc == 2) { out->verb = kVerbTrip; return true; }
  if (!strcmp(verb, "dbg?") && argc == 2) { out->verb = kVerbDebug; return true; }
  if (!strcmp(verb, "off") && argc == 2) { out->verb = kVerbOff; return true; }
  if (!strcmp(verb, "ack") && argc == 2) { out->verb = kVerbAck; return true; }
  if (!strcmp(verb, "arm") && argc == 6) {
    if (!parse_number(argv[2], 150, 1000, &a) || !parse_number(argv[3], 151, 1200, &b) ||
        !parse_number(argv[4], 0, 1000, &c) || !parse_number(argv[5], 0, 5000, &d)) {
      return false;
    }
    if (b <= a || (d != 0 && d < 300)) { return false; }
    out->verb = kVerbArm;
    out->stop_mm = (uint16_t)a;
    out->clear_mm = (uint16_t)b;
    out->lookahead_ms = (uint16_t)c;
    out->watchdog_ms = (uint16_t)d;
    return true;
  }
  if (!strcmp(verb, "st") && (argc == 3 || argc == 4)) {
    if (!parse_number(argv[2], 0, 8, &a)) { return false; }
    if (argc == 4 && !parse_number(argv[3], 0, 8, &b)) { return false; }
    out->verb = kVerbState;
    out->glyph = (uint8_t)a;
    out->step = (uint8_t)b;
    return true;
  }
  return false;
}

struct StatusReport {
  uint32_t sequence;    // readings since boot: the same number twice is the same reading
  uint32_t age_ms;      // age of the newest reading when the reply was written
  uint16_t range_mm;    // median of the last 0.2 s; 0 when no target was seen
  bool range_valid;
  uint8_t state;        // GuardState
  uint8_t cause;        // GuardCause of the last trip
  uint16_t trips;       // trips since boot
  int16_t battery_pct;  // -1 unknown
};

// "opg <sequence> <age_ms> <mm> <valid> <state> <cause> <trips> <battery>"
inline int format_status(char *buffer, size_t size, const StatusReport &r) {
  return snprintf(buffer, size, "opg %lu %lu %u %u %u %u %u %d",
                  (unsigned long)r.sequence, (unsigned long)r.age_ms, (unsigned)r.range_mm,
                  r.range_valid ? 1u : 0u, (unsigned)r.state, (unsigned)r.cause,
                  (unsigned)r.trips, (int)r.battery_pct);
}

inline int format_trip(char *buffer, size_t size, uint32_t now_ms, uint32_t sequence, const Trial &t) {
  return snprintf(buffer, size, "opt %lu %lu %lu %lu %u %u %u",
                  (unsigned long)now_ms, (unsigned long)sequence,
                  (unsigned long)t.armed_ms, (unsigned long)t.first_ms,
                  (unsigned)t.first_mm, (unsigned)t.range_trips, (unsigned)t.other_trips);
}

struct DebugReport {
  uint32_t budget_us;     // timing budget in use
  uint16_t period_ms;     // time between the last two readings
  uint32_t complete;      // readings with status 11 (range complete)
  uint32_t other;         // readings with any other status
  uint8_t last_status;    // device status of the newest reading
  uint16_t signal_fp97;   // its return signal rate
  uint32_t bus_errors;
  uint8_t init_error;     // Vl53l0x::InitError
};

// "opd <budget_us> <period_ms> <complete> <other> <status> <signal> <bus_errors> <init>"
inline int format_debug(char *buffer, size_t size, const DebugReport &r) {
  return snprintf(buffer, size, "opd %lu %u %lu %lu %u %u %lu %u",
                  (unsigned long)r.budget_us, (unsigned)r.period_ms, (unsigned long)r.complete,
                  (unsigned long)r.other, (unsigned)r.last_status, (unsigned)r.signal_fp97,
                  (unsigned long)r.bus_errors, (unsigned)r.init_error);
}

// The drone's answer to "[TELLO] battery?" arrives as "ETT <percent>".
inline bool parse_battery_reply(int argc, const char *const argv[], int16_t *pct) {
  long v = 0;
  if (argc != 2 || strcmp(argv[0], "ETT") != 0 || !parse_number(argv[1], 0, 100, &v)) { return false; }
  *pct = (int16_t)v;
  return true;
}

}  // namespace op

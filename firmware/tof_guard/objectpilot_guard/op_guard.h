// The range guard: decides on the controller, without the laptop, when to brake.
//
// The laptop's own guard needs a reading to cross the Wi-Fi link and a command to
// cross it back. This one runs where the sensor is. It brakes when the range,
// predicted a short time ahead with the closing speed, falls below the stop
// distance; when the sensor stops answering; and, if asked, when the laptop has
// been silent too long. It can only ask for a brake. It never commands motion.
#pragma once
#include <stdint.h>
#include "op_range_filter.h"

namespace op {

struct GuardConfig {
  uint16_t stop_mm;        // brake when the predicted range is below this
  uint16_t clear_mm;       // a trip ends after readings at or beyond this
  uint16_t lookahead_ms;   // how far ahead the range is predicted: the aircraft's response
                           // time (0.25 s delay + 0.45 s lag in our rc measurements)
  uint16_t watchdog_ms;    // brake after this much silence from the laptop; 0 = off
  uint8_t confirm;         // consecutive readings that must agree before a trip
  uint16_t rebrake_ms;     // shortest time between repeated brakes
  uint16_t stale_ms;       // no new reading for this long is a sensor fault
  uint16_t release_ms;     // readings must stay clear this long to end a trip

  GuardConfig()
      : stop_mm(300), clear_mm(400), lookahead_ms(700), watchdog_ms(0), confirm(2),
        rebrake_ms(100), stale_ms(250), release_ms(500) {}

  bool ok() const {
    return stop_mm >= 150 && stop_mm <= 1000 && clear_mm > stop_mm && clear_mm <= 1200 &&
           lookahead_ms <= 1000 && (watchdog_ms == 0 || (watchdog_ms >= 300 && watchdog_ms <= 5000));
  }
};

enum GuardState { kDisarmed = 0, kArmed = 1, kTripped = 2, kFault = 3 };
enum GuardCause { kCauseNone = 0, kCauseRange = 1, kCauseSensor = 2, kCauseWatchdog = 3 };

// Per-arm totals. The first decision survives release, retrips and repeated brakes.
struct Trial {
  uint32_t armed_ms, first_ms;
  uint16_t first_mm, range_trips, other_trips;
};

class Guard {
 public:
  static const int32_t kMaxClosingMmS = 1500;   // faster than the aircraft flies indoors
  static const uint16_t kRebrakeStepMm = 20;    // closer by this much since the last brake

  Guard()
      : state_(kDisarmed), cause_(kCauseNone), trips_(0), trip_mm_(0), last_brake_mm_(0), below_(0),
        last_brake_ms_(0), clear_since_ms_(0), armed_ms_(0), clear_running_(false),
        watchdog_fired_(false), trial_() {}

  bool arm(const GuardConfig &config, uint32_t now_ms) {
    if (!config.ok()) { return false; }
    config_ = config;
    state_ = kArmed;
    below_ = 0;
    clear_running_ = false;
    watchdog_fired_ = false;
    armed_ms_ = now_ms;
    trial_ = Trial();
    trial_.armed_ms = now_ms;
    return true;
  }
  void disarm() { state_ = kDisarmed; below_ = 0; }
  // The laptop has seen the trip and takes over.
  void acknowledge() {
    if (state_ == kTripped) { state_ = kArmed; below_ = 0; clear_running_ = false; }
  }

  // After every completed measurement. True: send the brake now.
  bool on_sample(uint32_t now_ms, const RangeTracker &ranges) {
    if (state_ == kDisarmed) { return false; }
    if (state_ == kFault) { state_ = kArmed; below_ = 0; }   // the sensor answers again
    uint16_t mm = 0;
    const bool seen = ranges.median(now_ms, 3, 100, &mm);
    int32_t closing = 0;
    if (!ranges.closing_speed(now_ms, 160, &closing) || closing < 0) { closing = 0; }
    if (closing > kMaxClosingMmS) { closing = kMaxClosingMmS; }
    const int32_t predicted = (int32_t)mm - closing * (int32_t)config_.lookahead_ms / 1000;

    if (state_ == kArmed) {
      const bool below = seen && predicted < (int32_t)config_.stop_mm;
      below_ = below ? (uint8_t)(below_ < 250 ? below_ + 1 : 250) : 0;
      if (below_ >= config_.confirm) {
        state_ = kTripped;
        cause_ = kCauseRange;
        trips_++;
        trip_mm_ = mm;
        if (trial_.range_trips++ == 0) {
          trial_.first_ms = now_ms;
          trial_.first_mm = mm;
        }
        last_brake_mm_ = mm;
        clear_running_ = false;
        last_brake_ms_ = now_ms;
        return true;
      }
      return false;
    }
    // Tripped. The laptop may not have seen the trip yet and may still command
    // forward: brake again each time the target has come kRebrakeStepMm closer
    // while the prediction is inside the stop distance. The trip ends after
    // release_ms of readings at or beyond clear_mm. No target seen is not "clear".
    if (seen && mm >= config_.clear_mm) {
      if (!clear_running_) { clear_running_ = true; clear_since_ms_ = now_ms; }
      if ((uint32_t)(now_ms - clear_since_ms_) >= config_.release_ms) {
        state_ = kArmed;
        below_ = 0;
        clear_running_ = false;
      }
      return false;
    }
    clear_running_ = false;
    if (seen && predicted < (int32_t)config_.stop_mm &&
        (uint32_t)mm + kRebrakeStepMm <= last_brake_mm_ &&
        (uint32_t)(now_ms - last_brake_ms_) >= config_.rebrake_ms) {
      last_brake_ms_ = now_ms;
      last_brake_mm_ = mm;
      return true;
    }
    return false;
  }

  // Every pass of the task loop. last_sample_ms: the newest measurement, or the
  // start of ranging when there is none yet. True: send the brake now.
  bool on_tick(uint32_t now_ms, uint32_t last_sample_ms, uint32_t last_host_ms) {
    if (state_ == kDisarmed) { return false; }
    bool brake = false;
    if (state_ != kFault && (uint32_t)(now_ms - last_sample_ms) > config_.stale_ms &&
        (uint32_t)(now_ms - armed_ms_) > config_.stale_ms) {
      state_ = kFault;          // blind: stop once and tell the laptop
      cause_ = kCauseSensor;
      trial_.other_trips++;
      trips_++;
      brake = true;
    }
    if (config_.watchdog_ms != 0) {
      const uint32_t heard = ((int32_t)(last_host_ms - armed_ms_) > 0) ? last_host_ms : armed_ms_;
      const bool silent = (uint32_t)(now_ms - heard) > config_.watchdog_ms;
      if (!silent) {
        watchdog_fired_ = false;
      } else if (!watchdog_fired_) {
        watchdog_fired_ = true;
        cause_ = kCauseWatchdog;
        trial_.other_trips++;
        trips_++;
        last_brake_ms_ = now_ms;
        brake = true;
      } else if ((uint32_t)(now_ms - last_brake_ms_) >= 1000) {
        last_brake_ms_ = now_ms;   // still silent: once a second
        brake = true;
      }
    }
    return brake;
  }

  const Trial &trial() const { return trial_; }
  GuardState state() const { return state_; }
  GuardCause cause() const { return cause_; }
  uint16_t trips() const { return trips_; }          // counts up; survives a release
  uint16_t trip_mm() const { return trip_mm_; }      // median range at the last range trip
  const GuardConfig &config() const { return config_; }

 private:
  GuardConfig config_;
  GuardState state_;
  GuardCause cause_;
  uint16_t trips_, trip_mm_, last_brake_mm_;
  uint8_t below_;
  uint32_t last_brake_ms_, clear_since_ms_, armed_ms_;
  bool clear_running_, watchdog_fired_;
  Trial trial_;
};

}  // namespace op

// Recent range readings: a median that drops single outliers and the closing speed.
#pragma once
#include <stdint.h>

namespace op {

class RangeTracker {
 public:
  static const int kCapacity = 16;   // 0.32 s of readings at a 20 ms budget

  RangeTracker() : head_(0), count_(0), sequence_(0), last_ms_(0), period_ms_(0) {}

  // Every completed measurement, valid or not. An invalid one is "no target seen".
  void push(uint32_t t_ms, uint16_t mm, bool valid) {
    if (sequence_ > 0) { period_ms_ = (uint16_t)(t_ms - last_ms_); }
    head_ = (head_ + 1) % kCapacity;
    t_[head_] = t_ms;
    mm_[head_] = mm;
    valid_[head_] = valid;
    if (count_ < kCapacity) { count_++; }
    sequence_++;
    last_ms_ = t_ms;
  }

  // Median of the valid readings among the newest `newest` readings that are no
  // older than max_age_ms. False when none of them is valid.
  bool median(uint32_t now_ms, int newest, uint32_t max_age_ms, uint16_t *out) const {
    uint16_t v[kCapacity];
    int n = 0;
    for (int k = 0; k < count_ && k < newest; k++) {
      const int i = index(k);
      if ((uint32_t)(now_ms - t_[i]) > max_age_ms) { break; }
      if (valid_[i]) { v[n++] = mm_[i]; }
    }
    if (n == 0) { return false; }
    for (int a = 1; a < n; a++) {            // insertion sort, n <= 16
      const uint16_t x = v[a];
      int b = a - 1;
      while (b >= 0 && v[b] > x) { v[b + 1] = v[b]; b--; }
      v[b + 1] = x;
    }
    *out = (n % 2) ? v[n / 2] : (uint16_t)((v[n / 2 - 1] + v[n / 2] + 1) / 2);
    return true;
  }

  // Closing speed in mm/s, positive towards the target: the least-squares slope of
  // the valid readings of the last window_ms. False with fewer than three readings
  // or less than 30 ms between the first and the last.
  bool closing_speed(uint32_t now_ms, uint32_t window_ms, int32_t *mm_per_s) const {
    int64_t n = 0, st = 0, sd = 0, stt = 0, std_ = 0;
    int32_t t_min = 0, t_max = 0;
    for (int k = 0; k < count_; k++) {
      const int i = index(k);
      const uint32_t age = (uint32_t)(now_ms - t_[i]);
      if (age > window_ms) { break; }
      if (!valid_[i]) { continue; }
      const int32_t t = -(int32_t)age;       // ms, zero at now
      if (n == 0) { t_min = t_max = t; }
      if (t < t_min) { t_min = t; }
      if (t > t_max) { t_max = t; }
      n++;
      st += t;
      sd += mm_[i];
      stt += (int64_t)t * t;
      std_ += (int64_t)t * mm_[i];
    }
    const int64_t den = n * stt - st * st;
    if (n < 3 || t_max - t_min < 30 || den == 0) { return false; }
    const int64_t slope_um_per_ms = ((n * std_ - st * sd) * 1000) / den;   // mm/s
    *mm_per_s = (int32_t)(-slope_um_per_ms);
    return true;
  }

  bool newest(uint16_t *mm, bool *valid, uint32_t *t_ms) const {
    if (count_ == 0) { return false; }
    *mm = mm_[head_];
    *valid = valid_[head_];
    *t_ms = t_[head_];
    return true;
  }

  uint32_t sequence() const { return sequence_; }   // readings since boot
  uint32_t last_ms() const { return last_ms_; }
  uint16_t period_ms() const { return period_ms_; } // time between the last two readings
  bool empty() const { return count_ == 0; }

 private:
  int index(int k) const { return (head_ - k + 2 * kCapacity) % kCapacity; }   // k-th newest

  uint32_t t_[kCapacity];
  uint16_t mm_[kCapacity];
  bool valid_[kCapacity];
  int head_, count_;
  uint32_t sequence_, last_ms_;
  uint16_t period_ms_;
};

}  // namespace op

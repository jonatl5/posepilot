// A register model of the VL53L0X and a clock for the host tests.
//
// It models what the driver depends on: paged registers (0xFF selects the page),
// the model ID, the reference-SPAD read-out, single-shot calibration, back-to-back
// ranging that overwrites an unread result, the 12-byte result block and the
// interrupt status that is cleared by writing 0x0B. Ranges come from a function of
// time supplied by the test. It is our reading of the device, not ST's model.
#pragma once
#include <stdint.h>
#include <string.h>
#include <vector>
#include "../objectpilot_guard/op_vl53l0x.h"

struct FakeWrite { uint8_t page, reg, value; };

class FakeVl53l0x : public op::I2CBus, public op::Clock {
 public:
  typedef int (*RangeFn)(uint32_t t_ms, void *context);   // mm, or negative for no target

  FakeVl53l0x()
      : now(1000), period_ms(21), single_ms(30), present(true), fail_bus(false),
        spad_never_ready(false), calibration_never_done(false), frozen(false),
        forced_status(-1), transactions(0), overwritten(0), produced(0),
        range_fn(NULL), range_context(NULL), continuous_(false), single_(false), due_(0) {
    memset(mem_, 0, sizeof(mem_));
    mem_[0][0xC0] = 0xEE;                 // model ID
    mem_[0][0x91] = 0x3C;                 // stop variable
    mem_[1][0x91] = 0x3C;
    mem_[7][0x92] = 0x80 | 5;             // 5 aperture reference SPADs
    for (int i = 0; i < 6; i++) { mem_[0][0xB0 + i] = 0xFF; }
    mem_[0][0x01] = 0xFF;
    mem_[0][0x84] = 0x10;
  }

  // --- knobs ---
  uint32_t now;
  uint32_t period_ms;          // one measurement in back-to-back mode
  uint32_t single_ms;          // one single-shot measurement
  bool present, fail_bus, spad_never_ready, calibration_never_done, frozen;
  int forced_status;           // >= 0: every result carries this device status
  // --- observations ---
  uint32_t transactions, overwritten, produced;
  std::vector<FakeWrite> writes;
  RangeFn range_fn;
  void *range_context;

  uint8_t peek(uint8_t page, uint8_t reg) const { return mem_[page & 7][reg]; }
  void poke(uint8_t page, uint8_t reg, uint8_t value) { mem_[page & 7][reg] = value; }

  // --- clock ---
  uint32_t ms() { return now; }
  void sleep_ms(uint32_t ms) { advance(ms); }
  void advance(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) { now++; step(); }
  }

  // --- bus ---
  bool write(uint8_t address, uint8_t reg, const uint8_t *src, uint8_t count) {
    transactions++;
    if (!present || fail_bus || address != 0x29) { return false; }
    for (uint8_t i = 0; i < count; i++) { write_one((uint8_t)(reg + i), src[i]); }
    return true;
  }
  bool read(uint8_t address, uint8_t reg, uint8_t *dst, uint8_t count) {
    transactions++;
    if (!present || fail_bus || address != 0x29) { return false; }
    for (uint8_t i = 0; i < count; i++) { dst[i] = read_one((uint8_t)(reg + i)); }
    return true;
  }

 private:
  uint8_t page() const { return mem_[0][0xFF] & 7; }

  void write_one(uint8_t reg, uint8_t value) {
    if (reg == 0xFF) { mem_[0][0xFF] = value; push(0, reg, value); return; }
    const uint8_t p = page();
    push(p, reg, value);
    mem_[p][reg] = value;
    if (p == 0 && reg == 0x0B && (value & 0x01)) { mem_[0][0x13] &= (uint8_t)~0x07; }
    if (p == 0 && reg == 0x00) {
      if (value == 0x02) { continuous_ = true; single_ = false; due_ = now + period_ms; }
      else if (value & 0x01) {
        if (continuous_) { continuous_ = false; }             // stop request
        else if (!calibration_never_done) { single_ = true; due_ = now + single_ms; }
      }
    }
    if (p == 7 && reg == 0x83 && value == 0x00) { spad_polls_ = 0; }
  }

  uint8_t read_one(uint8_t reg) {
    if (reg == 0xFF) { return mem_[0][0xFF]; }
    const uint8_t p = page();
    if (p == 7 && reg == 0x83) {            // SPAD info strobe: ready on the third read
      if (spad_never_ready) { return 0x00; }
      return (++spad_polls_ >= 3) ? 0x10 : 0x00;
    }
    return mem_[p][reg];
  }

  void push(uint8_t p, uint8_t reg, uint8_t value) {
    FakeWrite w = { p, reg, value };
    writes.push_back(w);
  }

  void step() {
    if (frozen) { return; }
    if (single_ && (int32_t)(now - due_) >= 0) {
      single_ = false;
      mem_[0][0x00] &= (uint8_t)~0x01;
      mem_[0][0x13] |= 0x04;
    }
    if (continuous_ && (int32_t)(now - due_) >= 0) {
      due_ += period_ms;
      if (mem_[0][0x13] & 0x07) { overwritten++; }
      const int mm = range_fn ? range_fn(now, range_context) : -1;
      int status = (mm < 0) ? op::kStatusNoTarget : op::kStatusRangeComplete;
      if (forced_status >= 0) { status = forced_status; }
      const uint16_t value = (mm < 0) ? 8190 : (uint16_t)mm;
      uint8_t *b = &mem_[0][0x14];
      memset(b, 0, 12);
      b[0] = (uint8_t)((status << 3) | 0x01);
      b[2] = 0x20;                                   // 32.0 SPADs
      b[6] = (uint8_t)(mm < 0 ? 0x00 : 0x02);        // signal 4.0 or 0.06 MCPS
      b[7] = (uint8_t)(mm < 0 ? 0x08 : 0x00);
      b[9] = 0x10;                                   // ambient 0.125 MCPS
      b[10] = (uint8_t)(value >> 8);
      b[11] = (uint8_t)value;
      mem_[0][0x13] |= 0x04;
      produced++;
    }
  }

  uint8_t mem_[8][256];
  bool continuous_, single_;
  uint32_t due_;
  int spad_polls_ = 0;
};

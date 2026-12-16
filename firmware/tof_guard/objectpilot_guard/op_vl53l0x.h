// VL53L0X driver for the objectPilot range guard.
//
// The forward range sensor of the RoboMaster TT expansion kit is read by the
// manufacturer's library (RoboMaster/RMTT_Libs, RMTT_TOF.cpp) with ST's VL53L0X
// register sequence, at I2C address 0x29 on SDA 27 / SCL 26. This driver talks to
// the same chip and differs from that one in what the guard needs:
//
//   * poll() never waits. The library call blocks until a reading is ready (up to
//     its 500 ms timeout) while it holds the I2C bus lock, and returns on a timeout
//     without releasing that lock.
//   * Every reading comes with the device's own range status, signal rate and
//     ambient rate (the result block at 0x14), so "no target" and "hardware error"
//     are told apart from a range. The library returns the millimetres only.
//   * The timing budget is chosen by the caller (20 ms here, 200 ms in the stock
//     sketch), and bus errors are counted instead of ignored.
//
// The initialisation writes (reference SPAD selection, the tuning block, the
// reference calibrations) are fixed by ST's API (STSW-IMG005) and are the same
// writes, in the same order, as in RMTT_TOF.cpp / pololu/vl53l0x-arduino;
// host_test/check_against_reference.py compares them with that source.
//
// No Arduino dependency: the bus and the clock are interfaces, so the same code
// runs against a register model on the host (host_test/).
#pragma once
#include <stdint.h>

namespace op {

struct I2CBus {
  // Both return false when the device did not acknowledge.
  virtual bool write(uint8_t address, uint8_t reg, const uint8_t *src, uint8_t count) = 0;
  virtual bool read(uint8_t address, uint8_t reg, uint8_t *dst, uint8_t count) = 0;
  virtual ~I2CBus() {}
};

struct Clock {
  virtual uint32_t ms() = 0;
  virtual void sleep_ms(uint32_t ms) = 0;
  virtual ~Clock() {}
};

// Device range status, bits 6:3 of RESULT_RANGE_STATUS (ST API, DeviceError codes).
enum RangeStatus {
  kStatusNone = 0,
  kStatusVcselContinuity = 1,   // 1-3: hardware
  kStatusVcselWatchdog = 2,
  kStatusNoVhv = 3,
  kStatusNoTarget = 4,          // MSRC: return signal too weak
  kStatusSnr = 5,
  kStatusPhase = 6,             // 6, 9: phase out of bounds (wrap-around, far target)
  kStatusSigma = 7,
  kStatusTcc = 8,               // 8, 10: target below the minimum range
  kStatusPhaseConsistency = 9,
  kStatusMinClip = 10,
  kStatusRangeComplete = 11,    // the only status with a usable range
  kStatusUnderflow = 12,
  kStatusOverflow = 13,
  kStatusIgnoreThreshold = 14
};

struct RangeFrame {
  uint16_t mm;            // range in millimetres as the device reports it
  uint8_t status;         // RangeStatus
  uint16_t signal_fp97;   // return signal rate, MCPS in 9.7 fixed point
  uint16_t ambient_fp97;  // ambient rate, MCPS in 9.7 fixed point
  uint16_t spads_fp88;    // effective SPAD count, 8.8 fixed point

  // A target was ranged. 8190 and 8191 are what the device writes without one.
  bool valid() const { return status == kStatusRangeComplete && mm > 0 && mm < 8190; }
  bool hardware_error() const { return status >= kStatusVcselContinuity && status <= kStatusNoVhv; }
};

// ST's default tuning settings (vl53l0x_tuning.h): register, value.
struct RegValue { uint8_t reg, value; };
inline const RegValue *vl53l0x_tuning(unsigned *count) {
  static const RegValue table[] = {
  {0xFF, 0x01}, {0x00, 0x00}, {0xFF, 0x00}, {0x09, 0x00}, {0x10, 0x00}, {0x11, 0x00},
  {0x24, 0x01}, {0x25, 0xFF}, {0x75, 0x00}, {0xFF, 0x01}, {0x4E, 0x2C}, {0x48, 0x00},
  {0x30, 0x20}, {0xFF, 0x00}, {0x30, 0x09}, {0x54, 0x00}, {0x31, 0x04}, {0x32, 0x03},
  {0x40, 0x83}, {0x46, 0x25}, {0x60, 0x00}, {0x27, 0x00}, {0x50, 0x06}, {0x51, 0x00},
  {0x52, 0x96}, {0x56, 0x08}, {0x57, 0x30}, {0x61, 0x00}, {0x62, 0x00}, {0x64, 0x00},
  {0x65, 0x00}, {0x66, 0xA0}, {0xFF, 0x01}, {0x22, 0x32}, {0x47, 0x14}, {0x49, 0xFF},
  {0x4A, 0x00}, {0xFF, 0x00}, {0x7A, 0x0A}, {0x7B, 0x00}, {0x78, 0x21}, {0xFF, 0x01},
  {0x23, 0x34}, {0x42, 0x00}, {0x44, 0xFF}, {0x45, 0x26}, {0x46, 0x05}, {0x40, 0x40},
  {0x0E, 0x06}, {0x20, 0x1A}, {0x43, 0x40}, {0xFF, 0x00}, {0x34, 0x03}, {0x35, 0x44},
  {0xFF, 0x01}, {0x31, 0x04}, {0x4B, 0x09}, {0x4C, 0x05}, {0x4D, 0x04}, {0xFF, 0x00},
  {0x44, 0x00}, {0x45, 0x20}, {0x47, 0x08}, {0x48, 0x28}, {0x67, 0x00}, {0x70, 0x04},
  {0x71, 0x01}, {0x72, 0xFE}, {0x76, 0x00}, {0x77, 0x00}, {0xFF, 0x01}, {0x0D, 0x01},
  {0xFF, 0x00}, {0x80, 0x01}, {0x01, 0xF8}, {0xFF, 0x01}, {0x8E, 0x01}, {0x00, 0x01},
  {0xFF, 0x00}, {0x80, 0x00}
};
  *count = sizeof(table) / sizeof(table[0]);
  return table;
}

class Vl53l0x {
 public:
  enum InitError {
    kOk = 0, kNoDevice, kBusError, kSpadTimeout, kBudgetTooShort, kCalibrationTimeout
  };
  enum Poll { kNoSample = 0, kSample = 1, kPollBusError = 2 };

  static const uint8_t kAddress = 0x29;
  static const uint32_t kMinBudgetUs = 20000;

  Vl53l0x(I2CBus *bus, Clock *clock)
      : bus_(bus), clock_(clock), stop_variable_(0), io_timeout_ms_(200), budget_us_(0),
        bus_errors_(0), error_(kOk) {}

  // Full initialisation, then the timing budget. False: see error().
  bool begin(uint32_t budget_us, uint16_t io_timeout_ms = 200) {
    error_ = kOk;
    bus_errors_ = 0;
    io_timeout_ms_ = io_timeout_ms;
    if (r8(kModelId) != 0xEE) { return fail(bus_errors_ ? kBusError : kNoDevice); }

    w8(kPadSclSdaExtsupHv, r8(kPadSclSdaExtsupHv) | 0x01);   // 2.8 V I/O, as the stock sketch
    w8(0x88, 0x00);                                          // I2C standard mode
    w8(0x80, 0x01); w8(0xFF, 0x01); w8(0x00, 0x00);
    stop_variable_ = r8(0x91);
    w8(0x00, 0x01); w8(0xFF, 0x00); w8(0x80, 0x00);

    // No MSRC and pre-range signal-rate limit checks; final-range limit 0.25 MCPS.
    w8(kMsrcConfigControl, r8(kMsrcConfigControl) | 0x12);
    w16(kFinalRangeMinCountRateRtnLimit, 32);                // 0.25 * 2^7
    w8(kSystemSequenceConfig, 0xFF);

    // Reference SPADs: enable the count stored in the device, from its first one.
    uint8_t spad_count = 0;
    bool aperture = false;
    if (!spad_info(&spad_count, &aperture)) { return fail(kSpadTimeout); }
    uint8_t map[6];
    rn(kGlobalConfigSpadEnablesRef0, map, 6);
    w8(0xFF, 0x01);
    w8(kDynamicSpadRefEnStartOffset, 0x00);
    w8(kDynamicSpadNumRequestedRefSpad, 0x2C);
    w8(0xFF, 0x00);
    w8(kGlobalConfigRefEnStartSelect, 0xB4);
    const uint8_t first = aperture ? 12 : 0;
    uint8_t enabled = 0;
    for (uint8_t i = 0; i < 48; i++) {
      if (i < first || enabled == spad_count) {
        map[i / 8] &= (uint8_t)~(1 << (i % 8));
      } else if ((map[i / 8] >> (i % 8)) & 0x1) {
        enabled++;
      }
    }
    wn(kGlobalConfigSpadEnablesRef0, map, 6);

    unsigned tuning_count = 0;
    const RegValue *tuning = vl53l0x_tuning(&tuning_count);
    for (unsigned i = 0; i < tuning_count; i++) { w8(tuning[i].reg, tuning[i].value); }

    // Interrupt on a new sample, active low; the status register is polled.
    w8(kSystemInterruptConfigGpio, 0x04);
    w8(kGpioHvMuxActiveHigh, r8(kGpioHvMuxActiveHigh) & (uint8_t)~0x10);
    w8(kSystemInterruptClear, 0x01);

    budget_us_ = timing_budget();
    w8(kSystemSequenceConfig, 0xE8);          // DSS, pre-range, final range
    set_timing_budget(budget_us_);            // recompute for this sequence

    w8(kSystemSequenceConfig, 0x01);
    if (!ref_calibration(0x40)) { return fail(kCalibrationTimeout); }   // VHV
    w8(kSystemSequenceConfig, 0x02);
    if (!ref_calibration(0x00)) { return fail(kCalibrationTimeout); }   // phase
    w8(kSystemSequenceConfig, 0xE8);

    if (!set_timing_budget(budget_us)) { return fail(kBudgetTooShort); }
    if (bus_errors_) { return fail(kBusError); }
    return true;
  }

  // Back-to-back ranging: the device starts the next measurement as one ends.
  bool start() {
    w8(0x80, 0x01); w8(0xFF, 0x01); w8(0x00, 0x00);
    w8(0x91, stop_variable_);
    w8(0x00, 0x01); w8(0xFF, 0x00); w8(0x80, 0x00);
    return w8(kSysrangeStart, 0x02);
  }

  bool stop() {
    w8(kSysrangeStart, 0x01);
    w8(0xFF, 0x01); w8(0x00, 0x00); w8(0x91, 0x00); w8(0x00, 0x01);
    return w8(0xFF, 0x00);
  }

  // One bus transaction when nothing is ready, three when a reading is. Never waits.
  Poll poll(RangeFrame *frame) {
    uint8_t ready = 0;
    if (!bus_->read(kAddress, kResultInterruptStatus, &ready, 1)) { bus_errors_++; return kPollBusError; }
    if ((ready & 0x07) == 0) { return kNoSample; }
    uint8_t b[12];
    if (!bus_->read(kAddress, kResultRangeStatus, b, 12)) { bus_errors_++; return kPollBusError; }
    if (!w8(kSystemInterruptClear, 0x01)) { return kPollBusError; }
    frame->status = (uint8_t)((b[0] & 0x78) >> 3);
    frame->spads_fp88 = (uint16_t)((b[2] << 8) | b[3]);
    frame->signal_fp97 = (uint16_t)((b[6] << 8) | b[7]);
    frame->ambient_fp97 = (uint16_t)((b[8] << 8) | b[9]);
    frame->mm = (uint16_t)((b[10] << 8) | b[11]);
    return kSample;
  }

  // The final-range timeout that fills the budget. False below 20 ms or when the
  // other steps of the sequence already use more.
  bool set_timing_budget(uint32_t budget_us) {
    if (budget_us < kMinBudgetUs) { return false; }
    Steps s;
    read_steps(&s);
    uint32_t used = kStartOverhead + kEndOverhead;
    if (s.tcc) { used += s.msrc_dss_tcc_us + kTccOverhead; }
    if (s.dss) { used += 2 * (s.msrc_dss_tcc_us + kDssOverhead); }
    else if (s.msrc) { used += s.msrc_dss_tcc_us + kMsrcOverhead; }
    if (s.pre_range) { used += s.pre_range_us + kPreRangeOverhead; }
    if (!s.final_range) { return true; }
    used += kFinalRangeOverhead;
    if (used > budget_us) { return false; }
    uint32_t mclks = us_to_mclks(budget_us - used, s.final_vcsel_pclks);
    if (s.pre_range) { mclks += s.pre_range_mclks; }
    if (!w16(kFinalRangeConfigTimeoutMacropHi, encode_timeout(mclks))) { return false; }
    budget_us_ = budget_us;
    return true;
  }

  uint32_t timing_budget() {
    Steps s;
    read_steps(&s);
    uint32_t budget = kStartOverhead + kEndOverhead;
    if (s.tcc) { budget += s.msrc_dss_tcc_us + kTccOverhead; }
    if (s.dss) { budget += 2 * (s.msrc_dss_tcc_us + kDssOverhead); }
    else if (s.msrc) { budget += s.msrc_dss_tcc_us + kMsrcOverhead; }
    if (s.pre_range) { budget += s.pre_range_us + kPreRangeOverhead; }
    if (s.final_range) { budget += s.final_range_us + kFinalRangeOverhead; }
    return budget;
  }

  uint32_t budget_us() const { return budget_us_; }
  uint32_t bus_errors() const { return bus_errors_; }
  InitError error() const { return error_; }

  // Timeouts are stored as (lsb << msb) + 1 macro clocks.
  static uint16_t decode_timeout(uint16_t reg) {
    return (uint16_t)((reg & 0x00FF) << (uint16_t)((reg & 0xFF00) >> 8)) + 1;
  }
  static uint16_t encode_timeout(uint32_t mclks) {
    if (mclks == 0) { return 0; }
    uint32_t ls = mclks - 1;
    uint16_t ms = 0;
    while ((ls & 0xFFFFFF00UL) > 0) { ls >>= 1; ms++; }
    return (uint16_t)((ms << 8) | (ls & 0xFF));
  }
  // Macro period in ns: 2304 PLL periods of 1655 ps per VCSEL period.
  static uint32_t macro_period_ns(uint8_t vcsel_pclks) {
    return (((uint32_t)2304 * vcsel_pclks * 1655) + 500) / 1000;
  }
  static uint32_t mclks_to_us(uint16_t mclks, uint8_t vcsel_pclks) {
    return ((mclks * macro_period_ns(vcsel_pclks)) + 500) / 1000;
  }
  static uint32_t us_to_mclks(uint32_t us, uint8_t vcsel_pclks) {
    const uint32_t period = macro_period_ns(vcsel_pclks);
    return ((us * 1000) + (period / 2)) / period;
  }

 private:
  enum Register {
    kSysrangeStart = 0x00, kSystemSequenceConfig = 0x01, kSystemInterruptConfigGpio = 0x0A,
    kSystemInterruptClear = 0x0B, kResultInterruptStatus = 0x13, kResultRangeStatus = 0x14,
    kFinalRangeMinCountRateRtnLimit = 0x44, kMsrcConfigTimeoutMacrop = 0x46,
    kDynamicSpadNumRequestedRefSpad = 0x4E, kDynamicSpadRefEnStartOffset = 0x4F,
    kPreRangeConfigVcselPeriod = 0x50, kPreRangeConfigTimeoutMacropHi = 0x51,
    kMsrcConfigControl = 0x60, kFinalRangeConfigVcselPeriod = 0x70,
    kFinalRangeConfigTimeoutMacropHi = 0x71, kGpioHvMuxActiveHigh = 0x84,
    kPadSclSdaExtsupHv = 0x89, kGlobalConfigSpadEnablesRef0 = 0xB0,
    kGlobalConfigRefEnStartSelect = 0xB6, kModelId = 0xC0
  };
  enum Overhead {   // microseconds, ST API
    kStartOverhead = 1910, kEndOverhead = 960, kMsrcOverhead = 660, kTccOverhead = 590,
    kDssOverhead = 690, kPreRangeOverhead = 660, kFinalRangeOverhead = 550
  };
  struct Steps {
    bool tcc, msrc, dss, pre_range, final_range;
    uint8_t pre_vcsel_pclks, final_vcsel_pclks;
    uint16_t pre_range_mclks;
    uint32_t msrc_dss_tcc_us, pre_range_us, final_range_us;
  };

  void read_steps(Steps *s) {
    const uint8_t config = r8(kSystemSequenceConfig);
    s->tcc = (config >> 4) & 0x1;
    s->dss = (config >> 3) & 0x1;
    s->msrc = (config >> 2) & 0x1;
    s->pre_range = (config >> 6) & 0x1;
    s->final_range = (config >> 7) & 0x1;
    s->pre_vcsel_pclks = (uint8_t)((r8(kPreRangeConfigVcselPeriod) + 1) << 1);
    const uint16_t msrc_mclks = (uint16_t)(r8(kMsrcConfigTimeoutMacrop) + 1);
    s->msrc_dss_tcc_us = mclks_to_us(msrc_mclks, s->pre_vcsel_pclks);
    s->pre_range_mclks = decode_timeout(r16(kPreRangeConfigTimeoutMacropHi));
    s->pre_range_us = mclks_to_us(s->pre_range_mclks, s->pre_vcsel_pclks);
    s->final_vcsel_pclks = (uint8_t)((r8(kFinalRangeConfigVcselPeriod) + 1) << 1);
    uint16_t final_mclks = decode_timeout(r16(kFinalRangeConfigTimeoutMacropHi));
    if (s->pre_range) { final_mclks = (uint16_t)(final_mclks - s->pre_range_mclks); }
    s->final_range_us = mclks_to_us(final_mclks, s->final_vcsel_pclks);
  }

  bool spad_info(uint8_t *count, bool *aperture) {
    w8(0x80, 0x01); w8(0xFF, 0x01); w8(0x00, 0x00);
    w8(0xFF, 0x06);
    w8(0x83, r8(0x83) | 0x04);
    w8(0xFF, 0x07);
    w8(0x81, 0x01);
    w8(0x80, 0x01);
    w8(0x94, 0x6b);
    w8(0x83, 0x00);
    const uint32_t start = clock_->ms();
    while (r8(0x83) == 0x00) {
      if ((uint32_t)(clock_->ms() - start) > io_timeout_ms_) { return false; }
      clock_->sleep_ms(1);
    }
    w8(0x83, 0x01);
    const uint8_t info = r8(0x92);
    *count = info & 0x7f;
    *aperture = ((info >> 7) & 0x01) != 0;
    w8(0x81, 0x00);
    w8(0xFF, 0x06);
    w8(0x83, r8(0x83) & (uint8_t)~0x04);
    w8(0xFF, 0x01); w8(0x00, 0x01);
    w8(0xFF, 0x00); w8(0x80, 0x00);
    return true;
  }

  bool ref_calibration(uint8_t vhv_init_byte) {
    w8(kSysrangeStart, 0x01 | vhv_init_byte);
    const uint32_t start = clock_->ms();
    while ((r8(kResultInterruptStatus) & 0x07) == 0) {
      if ((uint32_t)(clock_->ms() - start) > io_timeout_ms_) { return false; }
      clock_->sleep_ms(1);
    }
    w8(kSystemInterruptClear, 0x01);
    w8(kSysrangeStart, 0x00);
    return true;
  }

  bool fail(InitError e) { error_ = e; return false; }

  bool wn(uint8_t reg, const uint8_t *src, uint8_t count) {
    if (bus_->write(kAddress, reg, src, count)) { return true; }
    bus_errors_++;
    return false;
  }
  bool rn(uint8_t reg, uint8_t *dst, uint8_t count) {
    if (bus_->read(kAddress, reg, dst, count)) { return true; }
    bus_errors_++;
    for (uint8_t i = 0; i < count; i++) { dst[i] = 0; }
    return false;
  }
  bool w8(uint8_t reg, uint8_t value) { return wn(reg, &value, 1); }
  bool w16(uint8_t reg, uint16_t value) {
    const uint8_t b[2] = { (uint8_t)(value >> 8), (uint8_t)value };
    return wn(reg, b, 2);
  }
  uint8_t r8(uint8_t reg) { uint8_t v = 0; rn(reg, &v, 1); return v; }
  uint16_t r16(uint8_t reg) { uint8_t b[2]; rn(reg, b, 2); return (uint16_t)((b[0] << 8) | b[1]); }

  I2CBus *bus_;
  Clock *clock_;
  uint8_t stop_variable_;
  uint16_t io_timeout_ms_;
  uint32_t budget_us_;
  uint32_t bus_errors_;
  InitError error_;

};

}  // namespace op

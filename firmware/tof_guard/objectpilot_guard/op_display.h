// The 8 x 8 red/blue LED matrix of the expansion module as a status display.
//
//   rows 0-4  the planner's state as a 5 x 5 glyph in columns 1-5: blue while the
//             guard is armed, purple while it is not; a red "!" flashes after a
//             trip and a red "?" shows a sensor fault
//   row 0     column 7: lit while the laptop has been heard in the last second
//   row 5     step within the state (0-8 lights), blue
//   row 6     forward range, red: more lights as the target comes closer
//   row 7     battery: one light per 12.5 %, blue above 30 %, purple to 15 %, red below
//
// The frame is the 128-byte buffer of RMTT_Matrix::SetAllPWM: for LED i, row by
// row from the top left, byte 2i is blue and byte 2i+1 is red.
#pragma once
#include <stdint.h>
#include <string.h>

namespace op {

enum PlannerGlyph {
  kGlyphIdle = 0,      // -
  kGlyphListen = 1,    // V  waiting for the spoken target
  kGlyphSearch = 2,    // S
  kGlyphApproach = 3,  // A
  kGlyphArrived = 4,   // check mark
  kGlyphNext = 5,      // arrow: on the way to the next target
  kGlyphTrack = 6,     // T
  kGlyphLand = 7,      // L
  kGlyphError = 8,     // E
  kGlyphCount = 9,
  kGlyphTrip = 9,      // !  drawn by the controller itself
  kGlyphFault = 10     // ?
};

struct DisplayInput {
  uint8_t glyph;        // PlannerGlyph from the laptop
  uint8_t step;         // 0-8
  int16_t battery_pct;  // -1 unknown
  bool range_valid;
  uint16_t range_mm;
  uint8_t guard_state;  // GuardState
  bool host_alive;
  bool blink_on;        // toggled by the caller, about 2.5 Hz
};

inline const uint8_t *glyph_rows(uint8_t glyph) {
  // Five rows of five bits, bit 4 is the left column.
  static const uint8_t font[11][5] = {
    {0x00, 0x00, 0x1F, 0x00, 0x00},   // -
    {0x11, 0x11, 0x11, 0x0A, 0x04},   // V
    {0x0F, 0x10, 0x0E, 0x01, 0x1E},   // S
    {0x0E, 0x11, 0x1F, 0x11, 0x11},   // A
    {0x01, 0x02, 0x14, 0x08, 0x00},   // check mark
    {0x04, 0x02, 0x1F, 0x02, 0x04},   // arrow
    {0x1F, 0x04, 0x04, 0x04, 0x04},   // T
    {0x10, 0x10, 0x10, 0x10, 0x1F},   // L
    {0x1F, 0x10, 0x1E, 0x10, 0x1F},   // E
    {0x04, 0x04, 0x04, 0x00, 0x04},   // !
    {0x0E, 0x11, 0x06, 0x00, 0x04},   // ?
  };
  return font[glyph <= kGlyphFault ? glyph : kGlyphError];
}

inline void set_pixel(uint8_t frame[128], int row, int col, uint8_t blue, uint8_t red) {
  frame[2 * (8 * row + col)] = blue;
  frame[2 * (8 * row + col) + 1] = red;
}

// Lights of the range row: 0 with no target or beyond 1.2 m, 8 at 0.2 m or closer.
inline int range_lights(bool valid, uint16_t mm) {
  if (!valid || mm >= 1200) { return 0; }
  if (mm <= 200) { return 8; }
  return 1 + (int)((1200 - mm) * 7 / 1000);
}

// Lights of the battery row: one per started 12.5 %.
inline int battery_lights(int16_t pct) {
  if (pct < 0) { return 0; }
  if (pct > 100) { pct = 100; }
  return (pct * 2 + 24) / 25;
}

inline void compose_display(const DisplayInput &in, uint8_t frame[128], uint8_t bright = 255) {
  memset(frame, 0, 128);
  uint8_t glyph = in.glyph < kGlyphCount ? in.glyph : (uint8_t)kGlyphError;
  uint8_t blue = bright, red = (in.guard_state == 0) ? bright : 0;   // disarmed: purple
  bool draw = true;
  if (in.guard_state == 2) { glyph = kGlyphTrip; blue = 0; red = bright; draw = in.blink_on; }
  if (in.guard_state == 3) { glyph = kGlyphFault; blue = 0; red = bright; }
  if (draw) {
    const uint8_t *rows = glyph_rows(glyph);
    for (int r = 0; r < 5; r++) {
      for (int c = 0; c < 5; c++) {
        if (rows[r] & (0x10 >> c)) { set_pixel(frame, r, c + 1, blue, red); }
      }
    }
  }
  if (in.host_alive) { set_pixel(frame, 0, 7, bright, 0); }
  const int step = in.step > 8 ? 8 : in.step;
  for (int c = 0; c < step; c++) { set_pixel(frame, 5, c, bright / 3, 0); }
  const int near_lights = range_lights(in.range_valid, in.range_mm);
  for (int c = 0; c < near_lights; c++) { set_pixel(frame, 6, c, 0, bright); }
  const int cells = battery_lights(in.battery_pct);
  const bool low = in.battery_pct >= 0 && in.battery_pct < 15;
  const bool mid = in.battery_pct >= 15 && in.battery_pct <= 30;
  for (int c = 0; c < cells; c++) {
    set_pixel(frame, 7, c, low ? 0 : bright, (low || mid) ? bright : 0);
  }
  if (low && !in.blink_on) { set_pixel(frame, 7, 0, 0, 0); }   // the last light flashes
}

}  // namespace op

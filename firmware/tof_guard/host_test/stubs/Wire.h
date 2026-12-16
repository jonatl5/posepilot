#pragma once
#include <stdint.h>
#include <stddef.h>
class TwoWire {
 public:
  bool begin(int sda, int scl);
  void setClock(uint32_t hz);
  void beginTransmission(uint8_t address);
  size_t write(uint8_t value);
  uint8_t endTransmission();
  uint8_t requestFrom(uint8_t address, uint8_t count);
  int read();
};
extern TwoWire Wire;

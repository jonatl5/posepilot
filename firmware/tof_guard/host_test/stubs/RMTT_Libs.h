// The parts of RoboMaster/RMTT_Libs that the sketch uses, as declarations.
#pragma once
#include <Arduino.h>
#define RMTT_MATRIX_CS 16
#define RMTT_MATRIX_SW 8
enum IS31FL3733_LED_STATE { IS31FL3733_LED_STATE_OFF = 0, IS31FL3733_LED_STATE_ON = 1 };
#define RMTT_MATRIX_LED_ON IS31FL3733_LED_STATE_ON
extern uint8_t sem_init_f;
extern SemaphoreHandle_t rmttLibsI2cSemaphore;
#define RMTT_I2C_BUSY_LOCK() \
    do { \
        if (!sem_init_f) { sem_init_f = 1; rmttLibsI2cSemaphore = xSemaphoreCreateCounting(1, 1); } \
        xSemaphoreTake(rmttLibsI2cSemaphore, (TickType_t)0xFFFFFFFF); \
    } while (0)
#define RMTT_I2C_BUSY_UNLOCK() do { xSemaphoreGive(rmttLibsI2cSemaphore); } while (0)
class RMTT_RGB {
 public:
  static void Init();
  static void SetRGB(uint32_t r, uint32_t g, uint32_t b, uint32_t valueMax = 255);
};
class RMTT_Matrix {
 public:
  static void Init(uint8_t gcc);
  static void SetLEDStatus(uint8_t cs, uint8_t sw, IS31FL3733_LED_STATE state);
  static void SetAllPWM(uint8_t *val);
};

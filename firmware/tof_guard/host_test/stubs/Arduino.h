// Declarations only, enough for the compiler to parse the sketch on a PC.
// Signatures follow the ESP32 Arduino core as the stock TT sketch uses it.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

typedef void *SemaphoreHandle_t;
typedef void *TaskHandle_t;
typedef uint32_t TickType_t;
#define portMAX_DELAY 0xFFFFFFFFu
#define SERIAL_8N1 0x800001c

uint32_t millis();
void delay(uint32_t ms);
SemaphoreHandle_t xSemaphoreCreateMutex();
SemaphoreHandle_t xSemaphoreCreateCounting(uint32_t max, uint32_t initial);
int xSemaphoreTake(SemaphoreHandle_t s, TickType_t ticks);
int xSemaphoreGive(SemaphoreHandle_t s);
int xTaskCreateUniversal(void (*task)(void *), const char *name, uint32_t stack, void *arg,
                         unsigned priority, TaskHandle_t *handle, int core);

class HardwareSerial {
 public:
  void begin(unsigned long baud, uint32_t config = SERIAL_8N1, int rx = -1, int tx = -1);
  void setTimeout(unsigned long timeout);
  size_t readBytesUntil(char terminator, char *buffer, size_t length);
  size_t println(const char *text);
  int available();
  int read();
  size_t print(const char *text);
  size_t printf(const char *format, ...);
};
extern HardwareSerial Serial, Serial1;

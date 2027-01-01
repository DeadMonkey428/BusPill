// Minimal PC stand-in for the Arduino API used by tools.h.
#pragma once
#include <cstdint>
#include <initializer_list>
#include <string>
enum { PA0, PA1, PA9, PA10, PA15, PB3, PB4, PB5, PB6, PB7, PB8, PB9, NPINS };
enum { LOW, HIGH };
enum { INPUT, INPUT_PULLUP, OUTPUT, OUTPUT_OPEN_DRAIN };
void pinMode(int pin, int mode);
void digitalWrite(int pin, int v);
int digitalRead(int pin);
inline uint32_t SystemCoreClock = 48000000;
inline uint64_t nowUs;  // simulated time
inline void delayMicroseconds(int n) { nowUs += n; }
inline void noInterrupts() {}
inline void interrupts() {}
inline uint32_t millis() { static uint32_t t; return t++; }
inline void delay(int) {}
struct FakeSerial {
  std::string in, out;
  int available() { return (int)in.size(); }
  int read() { char c = in[0]; in.erase(0, 1); return (uint8_t)c; }
  int peek() { return (uint8_t)in[0]; }
  int write(const uint8_t *b, int n) { out.append((const char *)b, n); return n; }
  void print(const char *s) { out += s; }
  void print(uint32_t v) { out += std::to_string(v); }
};
extern FakeSerial Serial;

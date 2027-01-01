// PC test of command mode against a simulated I2C register device (0x48) and SPI flash.
// From a Visual Studio prompt in this folder:  cl /EHsc /std:c++17 /I. test_tools.cpp && test_tools
#include "../src/tools.h"
#include <cmath>
#include <cstdio>

FakeSerial Serial;
static int pinm[NPINS], level[NPINS];  // pin modes and output levels
static bool i2cFloating = false;  // open wires keep the last driven level
static bool pullups = true, stretchForever = false;

// I2C device: first written byte = register pointer, auto-increment
static uint8_t regs[256];
static bool devSda = true, active, reading, addressed, ackPhase, masterAck;
static int bits; static uint8_t shift, ptr; static int byteNo;
static bool lastScl = true, lastSda = true;
// SPI flash: 9F = JEDEC id, 03 aa aa aa = read (data = low address byte), 06 05 02 = write enable, status, program
static bool writeEnabled, writeLocked; static int busyReads; static std::string programmed; static uint32_t programmedAt;
static bool lastSck, miso; static int sbits; static uint8_t srx, sout; static int sbyte; static uint8_t scmd; static uint32_t saddr;

static bool wire(int p) {
  static bool held[NPINS];
  if (!i2cFloating) held[p] = true;
  else if (pinm[p] == OUTPUT_OPEN_DRAIN) { if (!level[p]) held[p] = false; return held[p]; }
  return pinm[p] == OUTPUT_OPEN_DRAIN ? (level[p] && pullups) : pinm[p] == INPUT_PULLUP || pullups; }
static bool sclWire() { return wire(PB6) && !stretchForever; }
static bool sdaWire() { return wire(PB7) && devSda; }

static void i2cEdge() {
  bool c = sclWire(), d = sdaWire();
  if (c && lastScl && d != lastSda) {
    active = !d; bits = 0; byteNo = 0; ackPhase = reading = addressed = false; devSda = true;
  } else if (active && c && !lastScl) {
    if (ackPhase) masterAck = !d;
    else { if (!reading) shift = shift << 1 | (d ? 1 : 0); bits++; }
  } else if (active && !c && lastScl) {
    if (ackPhase) {
      ackPhase = false; devSda = true; bits = 0;
      if (reading) { if (!masterAck) reading = addressed = false; else shift = regs[ptr++]; }
    } else if (bits == 8) {
      ackPhase = true; devSda = true;
      if (!reading) {
        bool ack = false, startRead = false;
        if (byteNo == 0) { addressed = ack = (shift >> 1) == 0x48; startRead = ack && (shift & 1); }
        else if (addressed) { ack = true; if (byteNo == 1) ptr = shift; else regs[ptr++] = shift; }
        byteNo++; devSda = !ack;
        if (startRead) { reading = true; masterAck = true; lastScl = c; lastSda = sdaWire(); return; }
      }
    }
    if (reading && !ackPhase) devSda = shift >> (7 - bits) & 1;
  }
  lastScl = c; lastSda = sdaWire();
}
static void spiEdge(int pin) {
  if (pin == PA15 && level[PA15]) {
    if (scmd == 6 && sbyte == 1) writeEnabled = !writeLocked;
    if (scmd == 2 && sbyte > 4) { writeEnabled = false; busyReads = 3; }
  }
  if (pin == PA15) { sbits = sbyte = 0; saddr = 0; sout = 0; }
  if (level[PA15] || pin == PA15) { lastSck = level[PB3]; miso = sout >> 7; return; }
  bool c = level[PB3];
  if (c && !lastSck) {
    srx = srx << 1 | (level[PB5] ? 1 : 0);
    sbits++;
  } else if (!c && lastSck) {
    sout <<= 1;
    if (sbits == 8) {
      static const uint8_t id[] = {0xEF, 0x40, 0x16};
      sbits = 0;
      if (sbyte == 0) scmd = srx; else if (sbyte < 4) saddr = saddr << 8 | srx;
      else if (scmd == 2 && writeEnabled) { programmedAt = saddr; programmed += (char)srx; }
      sbyte++;
      sout = scmd == 5 ? (writeEnabled ? 2 : 0) | (busyReads ? busyReads--, 1 : 0) : scmd == 0x9F ? (sbyte <= 3 ? id[sbyte - 1] : 0) : sbyte >= 4 ? (uint8_t)(saddr + sbyte - 4) : 0;
    }
    miso = sout >> 7;
  }
  lastSck = c;
}
// 1-Wire: two DS18B20, each answers in the time slots the master starts.
static bool owPullup = true, owFloating = false;  // floating: keeps the last driven level
struct Sensor {
  uint8_t rom[8]; int16_t raw;
  enum { IDLE, ROMCMD, SEARCH, MATCH, FUNCTION, SEND } st = IDLE;
  int n = 0; uint8_t sr = 0, out[9]; uint64_t lowUntil = 0; bool converted = false;
  void reset() { st = ROMCMD; n = 0; lowUntil = nowUs + 150; }
  bool sends(bool &bit) {  // in this slot
    if (st == SEARCH && n % 3 < 2) { bit = (rom[n / 24] >> (n / 3 % 8) & 1) ^ (n % 3); return true; }
    if (st == SEND) { bit = n < 72 ? out[n / 8] >> (n % 8) & 1 : 1; return true; }
    return false;
  }
  void slot(bool bit) {  // what the master wrote
    if (st == SEARCH) {
      if (n % 3 == 2 && bit != (rom[n / 24] >> (n / 3 % 8) & 1)) st = IDLE;
      if (++n == 192) st = IDLE;
    } else if (st == SEND) n++;
    else if (st == MATCH) { if (bit != (rom[n / 8] >> (n % 8) & 1)) st = IDLE; else if (++n == 64) { st = FUNCTION; n = 0; } }
    else if (st == ROMCMD || st == FUNCTION) {
      sr = sr >> 1 | (bit ? 128 : 0);
      if (++n < 8) return;
      n = 0;
      if (st == ROMCMD) st = sr == 0xF0 ? SEARCH : sr == 0x55 ? MATCH : sr == 0xCC ? FUNCTION : IDLE;
      else if (sr == 0x44) { converted = true; st = IDLE; }
      else if (sr == 0xBE) {
        uint8_t d[9] = {(uint8_t)raw, (uint8_t)(raw >> 8), 0x4B, 0x46, 0x7F, 0xFF, 0x0C, 0x10, 0};
        if (!converted) { d[0] = 0x50; d[1] = 5; }
        d[8] = owCrc(d, 8);
        memcpy(out, d, 9); st = SEND;
      } else st = IDLE;
    }
  }
};
static Sensor sensors[2];
static int sensorCount;
static bool owLow() { return pinm[PB9] == OUTPUT_OPEN_DRAIN && !level[PB9]; }
static uint64_t owFell; static bool owWasLow;
static void owEdge() {
  bool low = owLow();
  if (low == owWasLow) return;
  owWasLow = low;
  if (low) {
    owFell = nowUs;
    for (int i = 0; i < sensorCount; i++) { bool b; if (sensors[i].sends(b) && !b) sensors[i].lowUntil = nowUs + 30; }
  } else {
    uint64_t t = nowUs - owFell;
    for (int i = 0; i < sensorCount; i++) if (t >= 480) sensors[i].reset(); else sensors[i].slot(t < 15);
  }
}
static bool owWire() {
  if (owLow()) return false;
  for (int i = 0; i < sensorCount; i++) if (nowUs < sensors[i].lowUntil) return false;
  if (owFloating) return !owFell && !owWasLow;
  return owPullup || pinm[PB9] == INPUT_PULLUP;
}
static void changed(int p) { if (p == PB9) owEdge(); if (p == PB6 || p == PB7) i2cEdge(); if (p == PA15 || p == PB3) spiEdge(p); }
void pinMode(int p, int m) { pinm[p] = m; changed(p == PA15 || p == PB3 ? -1 : p); }
void digitalWrite(int p, int v) { if (level[p] == v) return; level[p] = v; changed(p); }
int digitalRead(int p) { return p == PB6 ? sclWire() : p == PB7 ? sdaWire() : p == PB4 ? miso : p == PB9 ? owWire() : level[p]; }

static uint8_t spiByte(uint8_t out) {
  uint8_t in = 0;
  for (int i = 7; i >= 0; i--) {
    digitalWrite(MOSI_PIN, out >> i & 1);
    digitalWrite(SCK_PIN, HIGH);
    in = in << 1 | (digitalRead(MISO_PIN) ? 1 : 0);
    digitalWrite(SCK_PIN, LOW);
  }
  return in;
}

// UART target: answers "AT" with "OK"
static std::string uartIn, uartOut; static uint32_t uartRate;
static void uartBegin(uint32_t baud) { uartRate = baud; uartIn.clear(); }
static void uartEnd() { uartRate = 0; }
static void uartPut(uint8_t b) { uartOut += (char)b; if (uartOut == "AT") uartIn = "OK"; }
static int uartGet() { if (uartIn.empty()) return -1; int b = (uint8_t)uartIn[0]; uartIn.erase(0, 1); return b; }
static uint32_t adcMillivolts(int c) { return c ? 0 : 3300; }
static uint32_t edges[3];  // what measure() returns, 0 = no signal
static bool measure(uint32_t *n, uint32_t *t, uint32_t *h) { *n = edges[0]; *t = edges[1]; *h = edges[2]; return edges[0]; }

static void owLine(bool high, bool) { drainLine(OW_PIN, high); }
static uint32_t pwmPsc, pwmPeriod, pwmHigh;
static void pwmStart(uint32_t p, uint32_t n, uint32_t h) { pwmPsc = p; pwmPeriod = n; pwmHigh = h; }
static uint8_t wave[128]; static uint32_t waveSteps;
static void waveStart(uint32_t p, uint32_t n, const uint8_t *t, uint32_t steps) { pwmPsc = p; pwmPeriod = n; waveSteps = steps; memcpy(wave, t, steps); }
static void pwmStop() { pwmPsc = 0; }

// SWD target, one step per clock: a Cortex-M with 4K of RAM at 0x20000000
static struct Target {
  bool present = true, drive = true, awake = false, collision = false, powered = false, sticky = false, half = false, badParity = false;
  int ones = 0, n = 0, waits = 0, halves = 0; uint32_t history = 0, in = 0, out = 0, tar = 0, buffer = 0, ram[1024] = {};
  enum { IDLE, ASK, TURN, ACK, READ, WRITE, BACK } st = IDLE;
  uint8_t ask = 0, ack = 0;
  uint32_t *at() { if (tar >> 12 != 0x20000) { sticky = true; return nullptr; } return &ram[(tar & 0xFFF) / 4]; }
  void next() { tar = (tar & ~0x3FFu) | ((tar + (half ? 2 : 4)) & 0x3FF); }  // wraps at 1K like the real one
  uint32_t load() {
    int reg = (ask >> 3 & 3) * 4;
    if (!(ask >> 1 & 1)) return reg == 0 ? 0x1BA01477 : reg == 4 ? (powered ? 0xF0000000 : 0) : reg == 12 ? buffer : 0;
    uint32_t was = buffer;
    if (reg == 12) { if (uint32_t *p = at()) buffer = *p; next(); }
    return was;
  }
  void store(uint32_t v) {
    int reg = (ask >> 3 & 3) * 4;
    if (!(ask >> 1 & 1)) { if (reg == 0 && v & 0x1E) sticky = false; if (reg == 4) powered = v >> 28 == 5; return; }
    if (reg == 0) half = (v & 7) == 1;
    if (reg == 4) tar = v;
    if (reg != 12) return;
    if (uint32_t *p = at()) { uint32_t m = !half ? ~0u : tar & 2 ? 0xFFFF0000 : 0xFFFF; *p = (*p & ~m) | (v & m); halves += half; }
    next();
  }
  bool clock(bool bit) {  // returns the level of the line
    if (!present) return true;
    if (drive) { history = history >> 1 | (uint32_t)bit << 31; if (bit) ones++; else { if (ones >= 50 && awake) { st = IDLE; n = 0; } ones = 0; } }
    if (history >> 16 == 0xE79E) { awake = true; st = IDLE; return bit; }
    if (!awake || ones >= 50) return bit;
    switch (st) {
      case IDLE: if (drive && bit) { st = ASK; in = 1; n = 1; } return bit;
      case ASK:
        in |= (uint32_t)bit << n;
        if (++n == 8) { ask = in; n = 0; st = (ask & 0xC0) == 0x80 && parity(ask >> 1 & 15) == (ask >> 5 & 1) ? TURN : IDLE; }
        return bit;
      case TURN:
        if (drive) collision = true;
        st = ACK; n = 0;
        ack = sticky && ask >> 1 != 0 && (ask & 0x1F) != 1 ? 4 : waits ? waits--, 2 : 1;
        return true;
      case ACK: {
        if (drive) collision = true;
        bool b = ack >> n & 1;
        if (++n == 3) { n = 0; in = 0; if (ack != 1) st = BACK; else if (ask >> 2 & 1) { out = load(); st = READ; } else st = WRITE, n = -1; }
        return b;
      }
      case READ: {
        if (drive) collision = true;
        bool b = n < 32 ? out >> n & 1 : parity(out) != badParity;
        if (++n == 33) st = BACK;
        return b;
      }
      case WRITE:
        if (n < 0) { if (drive) collision = true; n++; return true; }
        if (!drive) collision = true;
        if (n < 32) in |= (uint32_t)bit << n;
        else { if (bit != parity(in)) collision = true; store(in); st = IDLE; }
        n++;
        return bit;
      case BACK: if (drive) collision = true; st = IDLE; return true;
    }
    return bit;
  }
} target;
static void swdDrive(bool on) { target.drive = on; }
static void swdOut(uint32_t v, int bits) { for (; bits--; v >>= 1) target.clock(v & 1); }
static uint32_t swdIn(int bits) { uint32_t v = 0; for (int i = 0; i < bits; i++) if (target.clock(true)) v |= 1u << i % 32; return v; }

static int failed;
static void report(bool ok, const std::string &what, const std::string &want) {
  printf("%s  %.60s\n", ok ? "ok  " : "FAIL", what.c_str());
  if (!ok) { failed++; printf("  want %s\n  got  %s\n", want.c_str(), Serial.out.c_str()); }
}
// want ending in ... = only the beginning counts
static void check(const std::string &cmd, std::string want, const char *nextPrompt) {
  Serial.out.clear(); Serial.in = cmd + "\r\n"; toolsPoll();
  std::string shown = cmd.substr(0, 200) + "\r\n";  // echo, then the answer and a prompt
  bool ok;
  if (want.size() > 3 && want.substr(want.size() - 3) == "...") {
    std::string begin = shown + want.substr(0, want.size() - 3), end = std::string("\r\n") + nextPrompt;
    ok = Serial.out.compare(0, begin.size(), begin) == 0 && Serial.out.size() >= end.size() &&
         Serial.out.compare(Serial.out.size() - end.size(), end.size(), end) == 0;
  } else ok = Serial.out == shown + want + nextPrompt;
  report(ok, cmd, want);
}
static void expect(bool ok, const char *what) { report(ok, what, "see above"); }
static bool released() {
  for (int p = 0; p < NPINS; p++) if (pinm[p] != INPUT) return false;
  return uartRate == 0 && pwmPsc == 0;
}

int main() {
  const char *H = "BusPill> ", *U = "UART> ", *I = "I2C> ", *S = "SPI> ";
  setvbuf(stdout, nullptr, _IONBF, 0);  // show everything up to a crash
  toolsRelease();
  expect(released(), "starts with all pins off");
  check("", "", H);
  check("i", "BusPill " VERSION ", mode HiZ: all pins off\r\n...", H);
  check("?", "m [name]...", H);
  check("v", "PA0 3300 mV  PA1 0 mV\r\n", H);
  check("bogus", "unknown...", H);
  check("[0x90]", "unknown...", H);
  check("A PB8", "pins are off in HiZ...", H);
  check("@ PB8", "0\r\n", H);
  check("G 1000", "1000.00 Hz on PA0\r\n", H);  // the generator is the one output allowed in HiZ
  check("i", "BusPill " VERSION ", mode HiZ: all pins off but PA0\r\n...", H);
  check("A PB8", "pins are off in HiZ...", H);
  check("m hiz", "BusPill " VERSION ", mode HiZ: all pins off\r\n...", H);
  expect(released(), "  m hiz stops it");
  check("m", "1 HiZ  2 UART  3 I2C  4 SPI  5 1WIRE  6 SWD\r\n", "Mode> ");
  check("9", "unchanged\r\n", H);
  check("m xyz", "modes: ...", H);
  check("m", "1 HiZ  2 UART  3 I2C  4 SPI  5 1WIRE  6 SWD\r\n", "Mode> ");
  check("3", "BusPill " VERSION ", mode I2C...", I);

  check("scan", " 0x48  (W 0x90, R 0x91)\r\n", I);
  check("[0x90 0x10 0xDE 173 0b10111110]", "START  TX 0x90 ACK 0x10 ACK 0xDE ACK 0xAD ACK 0xBE ACK\r\nSTOP\r\n", I);
  check("[0x90 0x10 [0x91 r:3]", "START  TX 0x90 ACK 0x10 ACK\r\nSTART  TX 0x91 ACK  RX 0xDE ACK 0xAD ACK 0xBE NACK\r\nSTOP\r\n", I);
  check("[0x90 0x20 \"Hi\" 0x55:2]", "START  TX 0x90 ACK 0x20 ACK 0x48 ACK 0x69 ACK 0x55 ACK 0x55 ACK\r\nSTOP\r\n", I);
  check("[0x90 0x20 d:10 D:2 [0x91 r r r r]", "START  TX 0x90 ACK 0x20 ACK\r\nSTART  TX 0x91 ACK  RX 0x48 ACK 0x69 ACK 0x55 ACK 0x55 NACK\r\nSTOP\r\n", I);
  check("[0x40]", "START  TX 0x40 NACK\r\nSTOP\r\n", I);
  check("[0x90 0x11", "START  TX 0x90 ACK 0x11 ACK\r\n", I);  // a transaction may span lines
  check("[0x91 r]", "START  TX 0x91 ACK  RX 0xAD NACK\r\nSTOP\r\n", I);
  check("0x90", "error at: 0x90  (I2C starts with...", I);
  for (const char *bad : {"[0x90 0x100]", "[0x90 12z]", "[0x90 0x]", "[0x90 \"abc]", "[r:0]", "[r:70000]", "[r5]", "[0b2]", "[99999999999]"}) {
    uint8_t before = regs[0]; uint8_t p = ptr;
    check(bad, "error at: ...", I);
    expect(ptr == p && regs[0] == before && !active, "  nothing sent");
  }
  stretchForever = true;
  check("scan", "error: bus low...", I);
  check("[0x90]", "error: bus low...", I);
  stretchForever = false; pullups = false;
  check("scan", "error: bus low...", I);
  pullups = true;
  toolsRelease(); setMode(I2C);
  i2cFloating = true;
  check("scan", "error: bus low...", I);
  i2cFloating = false; pullups = false;
  check("P", "", I);
  check("scan", " 0x48  (W 0x90, R 0x91)\r\n", I);
  check("[0x90 0x10 [0x91 r:2]", "START  TX 0x90 ACK 0x10 ACK\r\nSTART  TX 0x91 ACK  RX 0xDE ACK 0xAD NACK\r\nSTOP\r\n", I);
  check("p", "", I);
  check("scan", "error: bus low...", I);
  pullups = true;
  check("A PB6", "pin is used...", I);
  check("A PB8", "1\r\n", I);
  expect(pinm[PB8] == OUTPUT && level[PB8], "  PB8 high");
  check("a pb8", "0\r\n", I);
  check("a PA11", "pins: ...", I);
  check("a PC13", "pins: ...", I);
  check("flash", "error at: ...", I);

  check("m spi", "BusPill " VERSION ", mode SPI...", S);
  expect(pinm[PB8] == INPUT && level[PA15] == 1, "mode change releases PB8, CS high");
  check("flash", "ID 0xEF 0x40 0x16  4096 KB\r\n", S);
  check("[0x9F r:3]", "CS low  TX 0x9F  RX 0xEF 0x40 0x16\r\nCS high\r\n", S);
  check("{0x9F 0xFF}", "CS low  TX 0x9F  RX 0x00  TX 0xFF  RX 0xEF\r\nCS high\r\n", S);
  check("dump 0x1FE 18", "0001FE: FE FF 00 01 02 03 04 05 06 07 08 09 0A 0B 0C 0D\r\n00020E: 0E 0F\r\n", S);
  check("dump 1", "dump <address> <count>\r\n", S);
  check("dump 0 0", "dump <address> <count>\r\n", S);
  check("dump 0x1000000 1", "dump <address> <count>\r\n", S);

  check("prog 0x0123F0 00fF7e80", "", S);
  expect(programmedAt == 0x123F0 && programmed == std::string("\0\xFF\x7E\x80", 4) && !busyReads && level[PA15], "  written, waited until it was done");
  check("prog 0xC0 " + std::string(128, '5'), "", S);
  expect(programmed.size() == 68, "  64 bytes");
  for (std::string bad : {"", "0", "0 123", "0 1g", "0 :0", "0 12 34", "0x1000000 11", "0xFF 1122"}) check("prog " + bad, "prog <address>...", S);
  check("prog 0 " + std::string(130, '5'), "prog <address>...", S);
  expect(programmed.size() == 68, "  nothing written");
  writeLocked = true;
  check("prog 0 11", "error: flash refuses to write\r\n", S);
  writeLocked = false; busyReads = 1 << 30;
  check("prog 0 11", "error: flash refuses to write\r\n", S);
  busyReads = 0;

  check("m 2", "BusPill " VERSION ", mode UART...", U);
  expect(uartRate == 115200, "  115200");
  check("baud 9600", "", U);
  expect(uartRate == 9600, "  9600");
  check("baud 300", "baud 1200...", U);
  check("[\"AT\"]", "TX 0x41 0x54  RX 0x4F'O' 0x4B'K'\r\n", U);
  check("r", "timeout\r\n", U);

  check("f", "PA10 no signal\r\n", U);
  edges[0] = 10; edges[1] = 480000; edges[2] = 12000;
  check("f", "PA10 1000.000 Hz  high 25.0 %\r\n", U);
  edges[2] += 3 * 48000;  // three periods too long
  check("f", "PA10 1000.000 Hz  high 25.0 %\r\n", U);
  edges[0] = 480000; edges[1] = 2880000; edges[2] = 3 + 6 * 8;
  check("f", "PA10 8000000.000 Hz  high 50.0 %\r\n", U);
  edges[0] = 1; edges[1] = 95000000; edges[2] = 9500000;
  check("f", "PA10 0.505 Hz  high 10.0 %\r\n", U);

  check("G", "G <1 to...", U);
  for (const char *bad : {"G 0", "G 8000001", "G 1000 0", "G 1000 100", "G 1000 50 1", "G x"}) check(bad, "G <1 to...", U);
  check("G 1000", "1000.00 Hz on PA0\r\n", U);
  expect(pwmPsc == 1 && pwmPeriod == 48000 && pwmHigh == 24000, "  48 MHz / 48000, half high");
  check("v", "PA0 generator  PA1 0 mV\r\n", U);
  check("@ PA0", "pin is used by the gen...", U);
  check("i", "BusPill " VERSION ", mode UART...", U);
  expect(Serial.out.find("generator 1000.00 Hz") != std::string::npos, "  i shows it");
  check("G 7 25", "7.00 Hz on PA0\r\n", U);
  check("G 7000000 1", "6857142.85 Hz on PA0\r\n", U);
  expect(pwmPeriod == 7 && pwmHigh == 1, "  at least one tick high");
  for (uint32_t hz = 1; hz <= 8000000; hz += hz / 3 + 1) {  // setting must be as close as the clock allows
    Serial.in = "G " + std::to_string(hz) + " 99\r"; toolsPoll();
    double got = 48e6 / pwmPsc / pwmPeriod, tick = (double)hz * hz / 48e6;
    if (pwmPsc > 65536 || pwmPeriod > 65536 || pwmHigh >= pwmPeriod || got - hz > tick + hz * 2e-5 || hz - got > tick + hz * 2e-5)
      expect(false, ("G " + std::to_string(hz)).c_str());
  }
  check("G 1000 sine", "1000.00 Hz sine on PA0\r\n", U);
  expect(waveSteps == 128 && pwmPsc * pwmPeriod == 375, "  128 steps of 375 ticks");
  auto near = [](int got, double want) { return got >= want - 1 && got <= want + 1; };
  for (uint32_t hz : {1u, 50u, 1464u, 1465u, 3000u, 10000u}) for (std::string shape : {"sine", "tri", "saw"}) {
    Serial.out.clear(); Serial.in = "G " + std::to_string(hz) + " " + shape + "\r"; toolsPoll();
    double got = 48e6 / pwmPsc / pwmPeriod / waveSteps;
    bool ok = got > hz * 0.997 && got < hz * 1.003 && waveSteps * hz <= 187500 && waveSteps >= 16 && pwmPeriod <= 65536;
    for (uint32_t i = 0; i < waveSteps; i++) {
      double x = (double)i / waveSteps;
      ok = ok && near(wave[i], shape == "sine" ? 127.5 + 127.5 * sin(2 * 3.14159265 * x)
                              : shape == "tri" ? 255 * (x < 0.5 ? 2 * x : 2 - 2 * x) : 255.0 * i / (waveSteps - 1));
    }
    expect(ok, ("  " + std::to_string(hz) + " Hz " + shape).c_str());
  }
  check("i", "BusPill " VERSION ", mode UART...", U);
  expect(Serial.out.find("Hz saw\r\n") != std::string::npos, "  i shows the shape");
  check("G 1000 triangle", "1000.00 Hz tri on PA0\r\n", U);
  for (const char *bad : {"G 10001 sine", "G 1000 foo", "G 1000 sine 50", "G 0 tri"}) check(bad, "G <1 to...", U);
  check("G 1000", "1000.00 Hz on PA0\r\n", U);
  check("g", "", U);
  expect(pwmPsc == 0, "  off");
  check("G 50", "50.00 Hz on PA0\r\n", U);

  check("m 5", "BusPill " VERSION ", mode 1WIRE...", "1WIRE> ");
  const char *W = "1WIRE> ";
  expect(pwmPsc == 0, "mode change stops the generator");
  check("scan", "no device\r\n", W);
  check("[", "RESET no device\r\n", W);
  const uint8_t ids[2][7] = {{0x28, 0xFF, 1, 2, 3, 4, 5}, {0x28, 0xFE, 1, 2, 3, 4, 5}};
  for (int i = 0; i < 2; i++) { memcpy(sensors[i].rom, ids[i], 7); sensors[i].rom[7] = owCrc(ids[i], 7); }
  sensors[0].raw = 345; sensors[1].raw = -2;  // 21.5625 and -0.125
  uint8_t known[] = {0x02, 0x1C, 0xB8, 0x01, 0, 0, 0};  // example from Maxim's application note 27
  expect(owCrc(known, 7) == 0xA2, "CRC of a known number");
  sensorCount = 1;
  check("[0xCC 0xBE r:2]", "RESET ok  TX 0xCC 0xBE  RX 0x50 0x05\r\n", W);
  sensorCount = 2;
  check("scan", " 0x28...", W);
  expect(Serial.out.find(" 0x28 0xFF 0x01") != std::string::npos && Serial.out.find(" 0x28 0xFE 0x01") != std::string::npos, "  both found");
  check("temp", " 0x28...", W);
  expect(Serial.out.find("  21.56 C\r\n") != std::string::npos && Serial.out.find("  -0.12 C\r\n") != std::string::npos, "  both temperatures");
  owPullup = false;
  check("scan", "error: line low...", W);
  check("[0xCC]", "RESET  error: line low...", W);
  owFloating = true; owFell = 0; sensorCount = 0;
  check("scan", "no device\r\n", W);
  owFell = 0;
  check("[", "RESET no device\r\n", W);
  owFloating = false; sensorCount = 2;
  check("P", "", W);
  check("scan", " 0x28...", W);
  owPullup = true;
  check("A PB9", "pin is used...", W);
  check("m uart", "BusPill " VERSION ", mode UART...", U);

  Serial.out.clear(); Serial.in = "r:\x1b[Dx\b2\r"; toolsPoll();
  expect(Serial.out.find("r:x\b \b2\r\ntimeout") == 0, "backspace, ignored arrow key");
  Serial.out.clear(); Serial.in = "\x1b[A\r"; toolsPoll();
  expect(Serial.out.find("r:2\r\ntimeout") == 0, "arrow up repeats the line");
  Serial.out.clear(); Serial.in = "D:60000\r\x03"; toolsPoll();
  expect(Serial.out.find("stopped") != std::string::npos && Serial.in.empty(), "Ctrl+C stops");
  check(std::string(300, 'x'), "error: line too long\r\n", U);
  Serial.in = "bridge\rabc"; toolsPoll();
  expect(menuBaud == 9600 && Serial.in == "abc", "bridge, rest of the input belongs to it");
  menuBaud = 0;
  const char *D = "SWD> ";
  check("m swd", "BusPill " VERSION ", mode SWD...", D);
  check("A PB3", "pin is used by this mode\r\n", D);
  check("a PB8", "0\r\n", D);
  check("read 0x20000000 1", "error: no target\r\n", D);  // not woken up yet
  check("id", "ID 1BA01477\r\n", D);
  check("write 0x20000000 0x12345678 0xFFFFFFFF 0 1", "", D);
  check("read 0x20000000 4", "20000000: 12345678 FFFFFFFF 00000000 00000001\r\n", D);
  check("half 0x20000010 0xDEADBEEF 0x5AA5", "", D);
  expect(target.halves == 4, "  four accesses of 16 bits");
  check("read 0x2000000C 9", "2000000C: 00000001 DEADBEEF 00005AA5 00000000 00000000\r\n20000020: 00000000 00000000 00000000 00000000\r\n", D);
  check("write 0x200003FC 0x11 0x22 0x33", "", D);  // over the 1K limit of the address counter
  check("read 0x200003FC 3", "200003FC: 00000011\r\n20000400: 00000022 00000033\r\n", D);
  target.waits = 20;
  check("read 0x20000000 1", "20000000: 12345678\r\n", D);
  target.waits = 1 << 30;
  check("write 0x20000000 1", "error: target is busy\r\n", D);
  target.waits = 0;
  check("read 0x20000000 1", "20000000: 12345678\r\n", D);
  check("write 0x30000000 1", "error: target refuses\r\n", D);
  check("read 0x20000000 1", "20000000: 12345678\r\n", D);  // works again
  check("read 0x30000000 1", "error: target refuses\r\n", D);
  target.badParity = true;
  check("read 0x20000000 1", "error: bad parity, check wires\r\n", D);
  target.badParity = false;
  for (const char *bad : {"read 0x20000001 1", "read 0x20000000", "read 0x20000000 0"}) check(bad, "read <address> <words>\r\n", D);
  for (const char *bad : {"write", "write 0x20000000", "write 0x20000002 1", "half 0x20000000 1 x", "write 0 0x100000000"}) check(bad, "write <address>...", D);
  target.present = false;
  check("id", "error: no target\r\n", D);
  expect(!target.collision, "never both sides drive SWDIO, all parities right");
  check("m hiz", "BusPill " VERSION ", mode HiZ...", H);
  expect(released(), "HiZ releases all pins");
  printf(failed ? "%d FAILED\n" : "all passed\n", failed);
  return failed != 0;
}

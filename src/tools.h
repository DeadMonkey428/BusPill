// Command mode: a Bus Pirate style prompt for UART, I2C, SPI, 1-Wire and SWD (see README.md).
// Buses are bit-banged on purpose: Wire + SPI do not fit into the C6's 32K flash.
#pragma once
#include <Arduino.h>
#include <string.h>

#define VERSION "2.4.0"

static const uint8_t SCL_PIN = PB6, SDA_PIN = PB7;
static const uint8_t CS_PIN = PA15, SCK_PIN = PB3, MISO_PIN = PB4, MOSI_PIN = PB5;
static const uint8_t OW_PIN = PB9;
static const uint8_t SWCLK_PIN = PB3, SWDIO_PIN = PB4;

// Hardware access, in main.cpp (simulated in the PC test)
static void uartBegin(uint32_t baud);
static void uartEnd();  // also releases the pins
static void uartPut(uint8_t b);
static int uartGet();  // -1 = nothing received
static uint32_t adcMillivolts(int channel);  // PA0 = 0, PA1 = 1
static void pwmStart(uint32_t prescaler, uint32_t period, uint32_t high);  // PA0, in clock ticks
// Fast PWM on PA0 whose pulse width steps through the table (0-255), one step per prescaler * period ticks.
static void waveStart(uint32_t prescaler, uint32_t period, const uint8_t *table, uint32_t steps);
static void pwmStop();  // also releases the pin
static void owLine(bool high, bool pullup);  // PB9, open drain; pinMode() is too slow for 1-Wire
// Signal at PA10: clock ticks that so many whole periods took, and ticks from a rising to a later falling edge.
static bool measure(uint32_t *periods, uint32_t *ticks, uint32_t *high);  // false = no edges
static uint8_t spiByte(uint8_t out);  // mode 0, highest bit first
static void swdDrive(bool on);  // SWDIO: output or input
static void swdOut(uint32_t v, int bits);  // lowest bit first, with one clock each
static uint32_t swdIn(int bits);

enum Mode : uint8_t { HIZ, UART, I2C, SPI_BUS, ONEWIRE, SWD_BUS };
static const char *const MODE_NAME[] = {"HiZ", "UART", "I2C", "SPI", "1WIRE", "SWD"};
static Mode mode;
static uint32_t uartBaud = 115200;
static uint32_t menuBaud;  // set by "bridge": bridge at this rate until Ctrl+X

static void put(const char *s) { Serial.print(s); }
static void newline() { put("\r\n"); }
static bool putDigits(uint8_t b) {  // false = PC stopped reading
  const char *d = "0123456789ABCDEF";
  char s[2] = {d[b >> 4], d[b & 15]};
  return Serial.write((const uint8_t *)s, 2) == 2;
}
static void putWord(uint32_t v) { for (int i = 24; i >= 0; i -= 8) putDigits(v >> i); }
static bool putHex(uint8_t b) { put(" 0x"); return putDigits(b); }
// Ctrl+C stops long commands; other input stays queued as the next command.
static bool stopped() {
  if (!Serial.available() || Serial.peek() != 3) return false;
  Serial.read();
  return true;
}

// --- I2C master, open drain, below 100 kHz ---
static bool i2cStuck;  // clock held low by a target for too long
static bool weakPullups;  // the chip's own 40k: works with short wires only

static void drainLine(uint8_t pin, bool v) {
  // The F1 has no pull-up on open-drain outputs, so "high" becomes an input with pull-up.
  if (weakPullups && v) pinMode(pin, INPUT_PULLUP);
  else {
    digitalWrite(pin, v);
    if (weakPullups) { pinMode(pin, OUTPUT_OPEN_DRAIN); digitalWrite(pin, LOW); }
  }
}
static void i2cWait() { delayMicroseconds(weakPullups ? 20 : 5); }
static void sda(bool v) { drainLine(SDA_PIN, v); i2cWait(); }
static void scl(bool v) {
  drainLine(SCL_PIN, v);
  if (v) {  // clock stretching
    uint32_t t = millis();
    while (!digitalRead(SCL_PIN))
      if (i2cStuck || millis() - t > 25) { i2cStuck = true; break; }
  }
  i2cWait();
}
static void i2cStart() { sda(1); scl(1); sda(0); scl(0); }
static void i2cStop() { sda(0); scl(1); sda(1); }
static bool i2cBit(bool v) { sda(v); scl(1); bool r = digitalRead(SDA_PIN); scl(0); return r; }
static bool i2cWrite(uint8_t b) {  // true = acknowledged
  for (int i = 7; i >= 0; i--) i2cBit(b >> i & 1);
  return !i2cBit(1);
}
static uint8_t i2cRead() {  // the caller sends ACK or NACK
  uint8_t b = 0;
  for (int i = 0; i < 8; i++) b = b << 1 | i2cBit(1);
  return b;
}
static void releaseLine(uint8_t p) {  // high through the pull-up
  digitalWrite(p, HIGH);
  pinMode(p, weakPullups ? INPUT_PULLUP : OUTPUT_OPEN_DRAIN);
}
static void i2cPins() { releaseLine(SCL_PIN); releaseLine(SDA_PIN); }
static bool i2cReady() {
  i2cStuck = false;
  i2cPins();
  delayMicroseconds(50);
  // Open wires may still read high: pull both low once and see whether they come back.
  // SDA only moves while SCL is low, so targets just see one clock pulse.
  scl(0); sda(0); sda(1); scl(1);
  // A target interrupted in mid-read may hold SDA: clock it free.
  for (int i = 0; i < 9 && !digitalRead(SDA_PIN); i++) { scl(0); scl(1); }
  if (!i2cStuck && digitalRead(SDA_PIN)) return true;
  i2cPins();
  put("error: bus low, pull-ups missing? (P = weak internal ones)");
  return false;
}

// --- 1-Wire master, standard speed. Interrupts are off where microseconds count. ---
static bool owReset() {  // true = a device answered
  owLine(0, weakPullups);
  delayMicroseconds(480);
  noInterrupts();
  owLine(1, weakPullups);
  delayMicroseconds(70);
  bool present = !digitalRead(OW_PIN);
  interrupts();
  delayMicroseconds(410);
  return present && digitalRead(OW_PIN);  // still low = no pull-up, not a device
}
static bool owBit(bool v) {  // writing 1 and reading are the same
  noInterrupts();
  owLine(0, weakPullups);
  delayMicroseconds(v ? 2 : 60);
  owLine(1, weakPullups);
  if (v) delayMicroseconds(8);
  bool r = digitalRead(OW_PIN);
  interrupts();
  delayMicroseconds(v ? 55 : 10);
  return r;
}
static uint8_t owByte(uint8_t out) {  // 0xFF = read
  uint8_t in = 0;
  for (int i = 0; i < 8; i++) in |= owBit(out >> i & 1) << i;
  return in;
}
static uint8_t owCrc(const uint8_t *p, int n) {  // over data and its CRC byte: 0 = good
  uint8_t crc = 0;
  while (n--) {
    crc ^= *p++;
    for (int i = 0; i < 8; i++) crc = crc & 1 ? crc >> 1 ^ 0x8C : crc >> 1;
  }
  return crc;
}
// Finds the next device after the one in rom. last = bit where the previous search turned
// to 0 although 1 was possible too (-1 = start); returns the new one, -1 = this was the
// last device, -2 = nothing answered.
static int owSearch(uint8_t *rom, int last) {
  if (!owReset()) return -2;
  owByte(0xF0);
  int turn = -1;
  for (int i = 0; i < 64; i++) {
    uint8_t &b = rom[i >> 3], mask = 1 << (i & 7);
    bool one = owBit(1), zero = owBit(1), v = one;
    if (one && zero) return -2;
    if (!one && !zero) {  // devices differ here
      v = i == last || (i < last && b & mask);
      if (!v) turn = i;
    }
    owBit(v);
    b = v ? b | mask : b & ~mask;
  }
  return turn;
}

// --- pins and modes ---
struct Pin { char port; uint8_t number, pin; Mode owner; };  // owner: mode that uses the pin
static const Pin PINS[] = {
  {'A', 0, PA0, HIZ}, {'A', 1, PA1, HIZ}, {'B', 8, PB8, HIZ}, {'B', 9, PB9, ONEWIRE},
  {'A', 9, PA9, UART}, {'A', 10, PA10, UART}, {'B', 6, PB6, I2C}, {'B', 7, PB7, I2C},
  {'A', 15, PA15, SPI_BUS}, {'B', 3, PB3, SPI_BUS}, {'B', 4, PB4, SPI_BUS}, {'B', 5, PB5, SPI_BUS}};

static bool busOpen;  // between [ and ]
static bool duplex;   // SPI, opened with {
static bool ackDue;   // I2C: a byte was read, ACK or NACK depends on what follows

static uint32_t pwmTicks;  // generator period, 0 = off
static const char *pwmShape;  // " sine" ..., empty for square

static void setMode(Mode m) {
  uartEnd();
  pwmStop();
  pwmTicks = 0;
  for (const Pin &p : PINS) pinMode(p.pin, INPUT);
  busOpen = duplex = ackDue = weakPullups = false;
  mode = m;
  if (m == UART) uartBegin(uartBaud);
  if (m == I2C) i2cPins();
  if (m == ONEWIRE) releaseLine(OW_PIN);
  if (m == SPI_BUS) {
    digitalWrite(CS_PIN, HIGH);
    digitalWrite(SCK_PIN, LOW);
    for (uint8_t p : {CS_PIN, SCK_PIN, MOSI_PIN}) pinMode(p, OUTPUT);
  }
  if (m == SWD_BUS) for (uint8_t p : {SWCLK_PIN, SWDIO_PIN}) { digitalWrite(p, HIGH); pinMode(p, OUTPUT); }
}
static void toolsRelease() { setMode(HIZ); }

static void prompt() {
  put(mode == HIZ ? "BusPill" : MODE_NAME[mode]);
  put("> ");
}
static void showMenu() {  // when the port opens
  put("\r\nBusPill " VERSION "  m = mode, ? = help\r\n");
  prompt();
}

// --- number parsing: 31, 0x1F, 0b11111 ---
static bool number(const char *&s, uint32_t max, uint32_t *out) {
  uint32_t base = 10, v = 0;
  if (s[0] == '0' && (s[1] | 32) == 'x') { base = 16; s += 2; }
  else if (s[0] == '0' && (s[1] | 32) == 'b') { base = 2; s += 2; }
  const char *first = s;
  for (;; s++) {
    uint32_t c = *s | 32, d = c >= 'a' ? c - 'a' + 10 : c >= '0' + 0u && c <= '9' ? c - '0' : 99;
    if (d >= base) break;
    if (v > (max - d) / base || d > max) return false;
    v = v * base + d;
  }
  *out = v;
  return s != first;
}
// Like number(), for command arguments: skips spaces before, needs a space or the end after.
static bool argument(const char *&s, uint32_t max, uint32_t *out) {
  while (*s == ' ') s++;
  return number(s, max, out) && (!*s || *s == ' ');
}
static bool atEnd(const char *s) {
  while (*s == ' ') s++;
  return !*s;
}

// --- bus syntax: [ { ] } r 0x1F "text" d D, each value with an optional :count ---
static const char *label;  // what the output line shows at the moment
static void section(const char *s) {
  if (!label || strcmp(label, s)) { if (label) put("  "); put(s); label = s; }
}
static void line(const char *s) { if (label) newline(); put(s); label = s; }

static void finishRead(bool ack) {
  if (!ackDue) return;
  ackDue = false;
  i2cBit(!ack);
  put(ack ? " ACK" : " NACK");
}
static bool showUart(int b) {
  section("RX");
  bool ok = putHex(b);
  if (b > ' ' && b < 127) { char s[4] = {'\'', (char)b, '\'', 0}; put(s); }
  return ok;
}

// One step of a transaction. false = stop here (the error is already shown).
static bool busStep(char op, uint8_t value) {
  switch (op) {
    case '[': case '{':
      if (mode == I2C) {
        finishRead(false);
        if (!busOpen) { if (label) { newline(); label = nullptr; } if (!i2cReady()) { label = ""; return false; } }
        i2cStart();
        line("START");
      } else if (mode == SPI_BUS) {
        digitalWrite(CS_PIN, LOW);
        duplex = op == '{';
        line("CS low");
      } else if (mode == ONEWIRE) {
        line("RESET");
        if (!digitalRead(OW_PIN)) { put("  error: line low, pull-up missing? (P = weak internal one)"); return false; }
        put(owReset() ? " ok" : " no device");
      } else while (uartGet() >= 0) {}  // forget what came in before
      busOpen = true;
      break;
    case ']':
      if (mode == I2C) {
        if (busOpen) { finishRead(false); i2cStop(); }
        line("STOP");
      } else if (mode == SPI_BUS) {
        digitalWrite(CS_PIN, HIGH);
        duplex = false;
        line("CS high");
      } else if (mode == UART) {  // show the answer, until nothing came for 50 ms
        for (uint32_t t = millis(); millis() - t < 50 && !stopped();) {
          int b = uartGet();
          if (b >= 0) { if (!showUart(b)) break; t = millis(); }
        }
      }
      busOpen = false;
      break;
    case 'r':
      if (mode == UART) {
        uint32_t t = millis();
        int b;
        while ((b = uartGet()) < 0)
          if (millis() - t > 1000 || stopped()) { section("timeout"); return false; }
        return showUart(b);
      }
      if (mode == I2C) {
        finishRead(true);
        value = i2cRead();
        ackDue = true;
      } else value = mode == ONEWIRE ? owByte(0xFF) : spiByte(0xFF);
      section("RX");
      if (!putHex(value)) return false;
      break;
    default:  // write
      if (mode == I2C) finishRead(false);
      section("TX");
      if (!putHex(value)) return false;
      if (mode == UART) uartPut(value);
      if (mode == ONEWIRE) owByte(value);
      if (mode == I2C) put(i2cWrite(value) ? " ACK" : " NACK");
      if (mode == SPI_BUS) {
        uint8_t in = spiByte(value);
        if (duplex) { section("RX"); putHex(in); }
      }
  }
  if (i2cStuck) { put("  error: clock stuck low"); busOpen = ackDue = false; i2cPins(); return false; }
  return true;
}

// Runs a transaction, or with run = false only checks it, so a typo never reaches the bus.
// Returns the position of the mistake, nullptr = fine.
static const char *transaction(const char *s, bool run) {
  bool open = busOpen;
  while (*s) {
    const char *at = s;
    char op = *s;
    uint32_t value = 0, count = 1;
    if (op == ' ' || op == ',') { s++; continue; }
    if (strchr("[{]}", op)) {
      s++;
      open = op == '[' || op == '{';
      if (run && !busStep(op == '}' ? ']' : op, 0)) return nullptr;
      continue;
    }
    if (op == '"') {
      const char *end = strchr(++s, '"');
      if (!end || (mode == I2C && !open)) return at;
      for (; s < end; s++) if (run && !busStep('w', *s)) return nullptr;
      s++;
      continue;
    }
    bool delay = (op | 32) == 'd';
    if (op == 'r' || delay) s++;
    else if (number(s, 255, &value)) op = 'w';
    else return at;
    if (*s == ':' && (!number(++s, 65535, &count) || !count)) return at;
    if (*s && !strchr(" ,[{]}\"", *s)) return at;
    if (mode == I2C && !open && !delay) return at;
    if (run && op == 'd') { delayMicroseconds(count); continue; }
    for (; run && count; count--) {
      if (stopped()) { section("stopped"); return nullptr; }
      if (op == 'D') ::delay(1);
      else if (!busStep(op, value)) return nullptr;
    }
  }
  return nullptr;
}

// --- commands ---
static void putRate() {  // pwmTicks in Hz with two decimals
  uint32_t rest = SystemCoreClock % pwmTicks;
  rest = pwmTicks > 1000000 ? rest / (pwmTicks / 100) : rest * 100 / pwmTicks;
  Serial.print((uint32_t)(SystemCoreClock / pwmTicks));
  put(rest < 10 ? ".0" : ".");
  Serial.print(rest);
  put(" Hz");
  put(pwmShape);
}

static void cmdInfo() {
  put("BusPill " VERSION ", mode ");
  put(MODE_NAME[mode]);
  switch (mode) {
    case HIZ: put(pwmTicks ? ": all pins off but PA0" : ": all pins off"); break;
    case UART:
      put("\r\nTX PA9  RX PA10  ");
      Serial.print(uartBaud);
      put(" baud 8N1");
      break;
    case I2C:
      put("\r\nSCL PB6  SDA PB7  weak pull-ups ");
      put(weakPullups ? "on" : "off");
      break;
    case SPI_BUS: put("\r\nCS PA15  SCK PB3  MISO PB4  MOSI PB5  mode 0"); break;
    case ONEWIRE:
      put("\r\nData PB9  weak pull-up ");
      put(weakPullups ? "on" : "off");
      break;
  }
  if (mode == SWD_BUS) put("\r\nSWCLK PB3  SWDIO PB4  reset with a PB8, @ PB8");
  put("\r\nPA0 PA1  volts, 3.3 V max   PA0  generator ");
  if (pwmTicks) putRate(); else put("off");
  newline();
}

static void cmdHelp() {
  put("m [name]  mode: hiz uart i2c spi 1wire swd\r\n"
      "i  info and pins     v  volts at PA0 PA1\r\n"
      "a PB8 / A PB8 / @ PB8  pin low / high / read\r\n"
      "G <Hz> [duty %]  square wave on PA0   g  off\r\n"
      "G <Hz> sine | tri | saw  same pin, needs a filter: 1k and 33 nF\r\n"
      "f  measure frequency and duty at PA10\r\n");
  if (mode == HIZ) return;
  if (mode == SWD_BUS) return put("id  connect     read <address> <words>\r\nwrite | half <address> <word> ...  32 or 2 x 16 bit\r\n");
  put("[ ]  start, stop     r:5  read 5\r\n"
      "0x1F 31 0b101 \"text\"  write     0x55:3  repeat\r\n"
      "d:10 D:10  wait us, ms     Ctrl+C  stop\r\n");
  put(mode == UART ? "baud <rate>   bridge  (Ctrl+X ends it)\r\n"
    : mode == I2C  ? "scan     p / P  weak pull-ups off / on\r\n"
    : mode == ONEWIRE ? "scan     temp  DS18B20     p / P  weak pull-up off / on\r\n"
                   : "{  start, also show bytes read while writing\r\nflash  ID     dump <address> <count>\r\nprog <address> <hex digits>  write into erased flash\r\n");
}

static void cmdScan() {
  if (!i2cReady()) return newline();
  busOpen = ackDue = false;
  bool found = false;
  for (uint8_t a = 0x08; a < 0x78 && !i2cStuck; a++) {
    i2cStart();
    bool ack = i2cWrite(a << 1);
    i2cStop();
    if (!ack || i2cStuck) continue;
    found = true;
    putHex(a);
    put("  (W");
    putHex(a << 1);
    put(", R");
    putHex(a << 1 | 1);
    put(")\r\n");
  }
  if (i2cStuck) { put("error: clock stuck low\r\n"); i2cPins(); }
  else if (!found) put("none\r\n");
}

// Lists all 1-Wire devices; with temp also reads the DS18x20 sensors.
static void cmdOneWire(bool temp) {
  if (!digitalRead(OW_PIN)) return put("error: line low, pull-up missing? (P = weak internal one)\r\n");
  if (!owReset()) return put("no device\r\n");
  if (temp) {  // all sensors measure at once
    owByte(0xCC);
    owByte(0x44);
    for (int i = 0; i < 750; i++) { if (stopped()) return put("stopped\r\n"); ::delay(1); }
  }
  uint8_t rom[8] = {0}, data[9];
  int last = -1;
  do {
    last = owSearch(rom, last);
    if (last < -1 || !rom[0] || owCrc(rom, 8))  // a dead line reads as zeros, whose CRC is "good"
      return put("error: bad answer, check wires and pull-up\r\n");
    for (uint8_t b : rom) putHex(b);
    if (temp && (rom[0] == 0x28 || rom[0] == 0x22 || rom[0] == 0x3B || rom[0] == 0x10)) {
      owReset();
      owByte(0x55);
      for (uint8_t b : rom) owByte(b);
      owByte(0xBE);
      for (uint8_t &b : data) b = owByte(0xFF);
      int32_t t = (int16_t)(data[1] << 8 | data[0]);
      if (rom[0] == 0x10) t *= 8;  // DS18S20: half degrees
      t = t * 100 / 16;
      if (owCrc(data, 9) || (!data[4] && !data[5])) put("  read error");
      else {
        put(t < 0 ? "  -" : "  ");
        uint32_t a = t < 0 ? -t : t;
        Serial.print(a / 100);
        put(a % 100 < 10 ? ".0" : ".");
        Serial.print(a % 100);
        put(" C");
      }
    }
    newline();
  } while (last >= 0 && !stopped());
}

// Splits a number of clock ticks into two 16 bit factors.
static void split(uint32_t ticks, uint32_t *prescaler, uint32_t *period) {
  uint32_t least = (ticks + 65535) / 65536, p = least;
  while (p <= 2 * least && ticks % p) p++;  // prefer one that divides evenly
  if (p > 2 * least) p = least;
  *prescaler = p;
  *period = (ticks + p / 2) / p;
  if (*period > 65536) *period = 65536;
}

// Sine, triangle or sawtooth. false = s names none of them.
static bool cmdWave(const char *s, uint32_t hz) {
  static const uint8_t QUARTER[] = {  // 255 * sin, 0 to 90 degrees
    0, 13, 25, 37, 50, 62, 74, 86, 98, 109, 120, 131, 142, 152, 162, 171, 180,
    189, 197, 205, 212, 219, 225, 231, 236, 240, 244, 247, 250, 252, 254, 255, 255};
  static const char *const SHAPES[] = {" sine", " tri", " saw"};
  static uint8_t table[128];
  while (*s == ' ') s++;
  int shape = 0;
  while (shape < 3 && strncmp(s, SHAPES[shape] + 1, 3)) shape++;  // "sin" or "triangle" are fine too
  while (*s >= 'a' && *s <= 'z') s++;
  if (shape == 3 || !atEnd(s)) return false;
  uint32_t steps = 128, prescaler, period;
  while (steps * hz > SystemCoreClock / 256) steps /= 2;  // not faster than the PWM, 256 ticks
  for (uint32_t i = 0; i < steps; i++) {
    uint32_t a = i * 128 / steps, quarter = a & 32 ? 32 - (a & 31) : a & 31;
    table[i] = shape == 0 ? (a < 64 ? 255 + QUARTER[quarter] : 255 - QUARTER[quarter]) / 2
             : shape == 1 ? (i < steps / 2 ? i : steps - i) * 510 / steps
                          : i * 255 / (steps - 1);
  }
  split((SystemCoreClock + steps * hz / 2) / (steps * hz), &prescaler, &period);
  waveStart(prescaler, period, table, steps);
  pwmTicks = steps * prescaler * period;
  pwmShape = SHAPES[shape];
  return true;
}

static void cmdGenerator(const char *s) {
  uint32_t hz, duty = 50, prescaler, period;
  bool ok = argument(s, 8000000, &hz) && hz;
  if (ok && hz <= 10000 && cmdWave(s, hz)) { putRate(); return put(" on PA0\r\n"); }
  if (!ok || (!atEnd(s) && !argument(s, 99, &duty)) || !duty || !atEnd(s))
    return put("G <1 to 8000000 Hz> [duty 1 to 99 %]  or  G <1 to 10000 Hz> sine | tri | saw\r\n");
  split((SystemCoreClock + hz / 2) / hz, &prescaler, &period);
  uint32_t high = (period * duty + 50) / 100;
  if (!high) high = 1;
  if (high == period) high--;
  pwmStart(prescaler, period, high);
  pwmTicks = prescaler * period;
  pwmShape = "";
  putRate();  // what the clock can really do
  put(" on PA0\r\n");
}

static void spiCommand(uint8_t cmd) {
  digitalWrite(CS_PIN, HIGH);
  busOpen = duplex = false;
  digitalWrite(CS_PIN, LOW);
  spiByte(cmd);
}

static void cmdFlash() {
  uint8_t id[3];
  spiCommand(0x9F);
  for (uint8_t &b : id) b = spiByte(0xFF);
  digitalWrite(CS_PIN, HIGH);
  if (id[0] == id[1] && id[1] == id[2]) return put("no flash found\r\n");
  put("ID");
  for (uint8_t b : id) putHex(b);
  if (id[2] >= 10 && id[2] < 32) { put("  "); Serial.print((uint32_t)1 << (id[2] - 10)); put(" KB"); }
  newline();
}

static void spiAddress(uint32_t address) { for (int i = 16; i >= 0; i -= 8) spiByte(address >> i); }

static char *digits(char *p, uint8_t b) {
  for (int i = 4; i >= 0; i -= 4) { uint8_t d = b >> i & 15; *p++ = d < 10 ? '0' + d : 'A' - 10 + d; }
  return p;
}
static void cmdDump(uint32_t address, uint32_t count) {
  spiCommand(0x03);
  spiAddress(address);
  while (count) {
    if (stopped()) { put("stopped\r\n"); break; }
    char row[7 + 16 * 3 + 2], *p = row;  // sent in one go, which is much faster
    for (int k = 16; k >= 0; k -= 8) p = digits(p, address >> k);
    *p++ = ':';
    for (int i = 0; i < 16 && count; i++, address++, count--) { *p++ = ' '; p = digits(p, spiByte(0xFF)); }
    *p++ = '\r';
    *p++ = '\n';
    size_t n = p - row;
    if (Serial.write((const uint8_t *)row, n) != n) break;
  }
  digitalWrite(CS_PIN, HIGH);
}

// Writes into erased flash. The bytes must not cross a 256 byte page, the chip would wrap around.
static void cmdProgram(const char *s) {
  uint32_t address;
  uint8_t data[64];
  size_t n = 0;
  bool good = argument(s, 0xFFFFFF, &address);
  while (*s == ' ') s++;
  for (uint8_t half = 0; good && *s; s++, half ^= 1) {
    char c = *s | 32;
    uint8_t d = c >= 'a' ? c - 'a' + 10 : c <= '9' ? c - '0' : 99;
    good = d < 16 && n < sizeof data && (half || s[1]);
    if (!good) break;
    if (half) data[n++] |= d; else data[n] = d << 4;
  }
  if (!good || !n || (address & 255) + n > 256) return put("prog <address> <hex digits>  up to 64 bytes within a 256 byte page\r\n");
  spiCommand(0x06);  // write enable
  spiCommand(0x05);
  uint8_t state = spiByte(0xFF);
  if (!(state & 2) || state & 1) { digitalWrite(CS_PIN, HIGH); return put("error: flash refuses to write\r\n"); }
  spiCommand(0x02);
  spiAddress(address);
  for (size_t i = 0; i < n; i++) spiByte(data[i]);
  spiCommand(0x05);
  for (uint32_t t = millis(); (state = spiByte(0xFF)) & 1 && millis() - t < 50;) {}
  digitalWrite(CS_PIN, HIGH);
  if (state & 1) put("error: flash stays busy\r\n");
}

static void cmdMeasure() {
  uint32_t n, ticks, high;
  put("PA10 ");
  if (!measure(&n, &ticks, &high)) return put("no signal\r\n");
  uint64_t milli = (uint64_t)n * SystemCoreClock * 1000 / ticks;
  uint32_t duty = (uint64_t)high * n % ticks * 1000 / ticks;  // high may be some whole periods too long
  Serial.print((uint32_t)(milli / 1000));
  char rest[] = {'.', (char)('0' + milli % 1000 / 100), (char)('0' + milli % 100 / 10), (char)('0' + milli % 10), 0};
  put(rest);
  put(" Hz  high ");
  Serial.print(duty / 10);
  put(".");
  Serial.print(duty % 10);
  put(" %\r\n");
}

// --- SWD: words in the memory of an ARM Cortex-M; what they mean is up to the PC ---
enum { DP = 0, AP = 1, RD = 2 };  // register address (0, 4, 8, 12) is added
static uint8_t swdAck;  // 1 = ok, 2 = wait, 4 = fault, 7 = nobody there, 0 = parity error

static bool parity(uint32_t v) { bool p = false; for (; v; v &= v - 1) p = !p; return p; }

static bool swd(uint8_t reg, uint32_t *data) {
  uint8_t ask = reg & 15;  // APnDP, RnW, A2, A3: same order as on the wire
  for (uint32_t start = millis();;) {
    swdOut(0x81 | ask << 1 | parity(ask) << 5, 8);
    swdDrive(false);
    swdIn(1);  // turnaround
    swdAck = swdIn(3);
    if (swdAck == 1) break;
    if (swdAck != 2 && swdAck != 4) swdIn(33);  // out of step: let a data phase pass
    swdIn(1);
    swdDrive(true);
    if (swdAck != 2 && swdAck != 4) swdAck = 7;
    if (swdAck != 2 || millis() - start > 100) return false;
  }
  if (reg & RD) {
    uint32_t v = swdIn(32);
    bool good = swdIn(1) == parity(v);
    swdIn(1);
    swdDrive(true);
    if (data) *data = v;
    if (!good) swdAck = 0;
    return good;
  }
  swdIn(1);
  swdDrive(true);
  swdOut(*data, 32);
  swdOut(parity(*data), 1);
  return true;
}
static bool swdWrite(uint8_t reg, uint32_t v) { return swd(reg, &v); }

static void swdEnd(bool ok) {
  if (!ok) {
    uint8_t why = swdAck;
    swdWrite(DP | 0, 0x1E);  // clears the error flags
    put(why == 2 ? "error: target is busy" : why == 4 ? "error: target refuses" : why == 7 ? "error: no target" : "error: bad parity, check wires");
    newline();
  }
  swdOut(0, 8);  // lets the last access finish
}

static void cmdSwdId() {
  uint32_t id, v = 0;
  swdOut(~0u, 32); swdOut(~0u, 28);  // line reset, JTAG to SWD, line reset
  swdOut(0xE79E, 16);
  swdOut(~0u, 32); swdOut(~0u, 28);
  swdOut(0, 8);
  bool ok = swd(DP | RD | 0, &id) && swdWrite(DP | 0, 0x1E) && swdWrite(DP | 8, 0) && swdWrite(DP | 4, 0x50000000);
  for (uint32_t t = millis(); ok && (v >> 28 & 0xA) != 0xA && millis() - t < 100;) ok = swd(DP | RD | 4, &v);  // power-up
  if (ok) { put("ID "); putWord(id); newline(); }
  swdEnd(ok);
}

static bool swdAt(uint32_t address, bool half) {
  return swdWrite(AP | 0, half ? 0x23000051 : 0x23000052) && swdWrite(AP | 4, address);
}

static void cmdSwdRead(uint32_t address, uint32_t count) {
  bool ok = true;
  while (count && ok) {
    if (stopped()) { put("stopped\r\n"); break; }
    uint32_t data[8], n = 8 - (address >> 2 & 7);  // up to the next multiple of 32, the counter of the chip wraps at 1K
    if (n > count) n = count;
    ok = swdAt(address, false) && swd(AP | RD | 12, nullptr);  // each read returns the value of the one before
    for (uint32_t i = 0; i < n && ok; i++) ok = swd(i < n - 1 ? AP | RD | 12 : DP | RD | 12, &data[i]);
    if (!ok) break;
    putWord(address);
    put(":");
    for (uint32_t i = 0; i < n; i++) { put(" "); putWord(data[i]); }
    newline();
    address += 4 * n;
    count -= n;
  }
  swdEnd(ok);
}

// half: as two 16 bit accesses, which the flash of an STM32F1 needs
static void cmdSwdWrite(const char *s, bool half) {
  uint32_t address, v;
  const char *a = s;
  bool good = argument(a, ~0u, &address) && !(address & 3) && !atEnd(a);
  for (const char *c = a; good && !atEnd(c);) good = argument(c, ~0u, &v);
  if (!good) return put("write <address> <word> ...   half: same, 16 bit at a time\r\n");
  bool ok = swdAt(address, half);
  for (; ok && !atEnd(a); address += 4) {
    argument(a, ~0u, &v);
    if (!(address & 0x3FF)) ok = swdWrite(AP | 4, address);
    ok = ok && swdWrite(AP | 12, v) && (!half || swdWrite(AP | 12, v));  // the upper half is taken from the upper bits
  }
  swdEnd(ok && swd(DP | RD | 12, nullptr));  // waits for the last one
}

static void cmdPin(char op, const char *s) {
  while (*s == ' ') s++;
  const Pin *found = nullptr;
  uint32_t n;
  if ((*s | 32) == 'p') {
    char port = s[1] & ~32;
    const char *d = s + 2;
    if (s[1] && argument(d, 15, &n) && atEnd(d))
      for (const Pin &p : PINS) if (p.port == port && p.number == n) found = &p;
  }
  if (!found) return put("pins: PA0 PA1 PA9 PA10 PA15 PB3-PB9\r\n");
  if (pwmTicks && found->pin == PA0) return put("pin is used by the generator, g = off\r\n");
  if (op != '@' && mode == HIZ) return put("pins are off in HiZ, choose a mode with m\r\n");
  if (mode == SWD_BUS ? found->pin == SWCLK_PIN || found->pin == SWDIO_PIN : found->owner != HIZ && found->owner == mode) {
    if (op != '@') return put("pin is used by this mode\r\n");
  } else if (op == '@') pinMode(found->pin, INPUT);
  else {
    digitalWrite(found->pin, op == 'A');
    pinMode(found->pin, OUTPUT);
  }
  put(digitalRead(found->pin) ? "1\r\n" : "0\r\n");
}

static bool choosing;  // the next line answers the mode menu

static bool chooseMode(const char *s) {
  while (*s == ' ') s++;
  for (int m = HIZ; m <= SWD_BUS; m++) {
    const char *name = MODE_NAME[m], *c = s;
    while (*name && (*c | 32) == (*name | 32)) { name++; c++; }
    if (*name) { c = s; if (*c == '1' + m) c++; else continue; }
    if (!atEnd(c)) continue;
    setMode((Mode)m);
    cmdInfo();
    return true;
  }
  return false;
}

// If s starts with this word, returns what follows it.
static const char *word(const char *s, const char *w) {
  size_t n = strlen(w);
  return !strncmp(s, w, n) && (!s[n] || s[n] == ' ') ? s + n : nullptr;
}

static void runCommand(const char *s) {
  const char *a;
  uint32_t x, y;
  while (*s == ' ') s++;
  if (choosing) {
    choosing = false;
    if (*s && !chooseMode(s)) put("unchanged\r\n");
    return;
  }
  if (!*s) return;
  if ((a = word(s, "m"))) {
    if (!atEnd(a)) { if (!chooseMode(a)) put("modes: hiz uart i2c spi 1wire swd\r\n"); return; }
    put("1 HiZ  2 UART  3 I2C  4 SPI  5 1WIRE  6 SWD\r\n");
    choosing = true;
    return;
  }
  if (strchr("aA@", *s) && (!s[1] || s[1] == ' ')) return cmdPin(*s, s + 1);
  if ((a = word(s, "?")) && atEnd(a)) return cmdHelp();
  if ((a = word(s, "i")) && atEnd(a)) return cmdInfo();
  if ((a = word(s, "v")) && atEnd(a)) {
    for (int c = 0; c < 2; c++) {
      put(c ? "  PA1 " : "PA0 ");
      if (!c && pwmTicks) { put("generator"); continue; }
      Serial.print(adcMillivolts(c));
      put(" mV");
    }
    return newline();
  }
  if ((a = word(s, "f")) && atEnd(a)) return cmdMeasure();
  if ((a = word(s, "G"))) return cmdGenerator(a);
  if ((a = word(s, "g")) && atEnd(a)) { pwmStop(); pwmTicks = 0; return; }
  if (mode == UART) {
    if ((a = word(s, "bridge")) && atEnd(a)) { menuBaud = uartBaud; return put("bridge, Ctrl+X ends it\r\n"); }
    if ((a = word(s, "baud"))) {
      if (!argument(a, 2000000, &x) || x < 1200 || !atEnd(a)) return put("baud 1200 to 2000000\r\n");
      uartBaud = x;
      uartBegin(x);
      return;
    }
  }
  if (mode == I2C || mode == ONEWIRE) {
    if ((a = word(s, "scan")) && atEnd(a)) return mode == I2C ? cmdScan() : cmdOneWire(false);
    if (mode == ONEWIRE && (a = word(s, "temp")) && atEnd(a)) return cmdOneWire(true);
    if ((*s | 32) == 'p' && atEnd(s + 1)) {
      weakPullups = *s == 'P';
      busOpen = ackDue = false;
      return mode == I2C ? i2cPins() : releaseLine(OW_PIN);
    }
  }
  if (mode == SPI_BUS) {
    if ((a = word(s, "flash")) && atEnd(a)) return cmdFlash();
    if ((a = word(s, "dump"))) {
      if (!argument(a, 0xFFFFFF, &x) || !argument(a, 0x1000000, &y) || !y || !atEnd(a))
        return put("dump <address> <count>\r\n");
      return cmdDump(x, y);
    }
    if ((a = word(s, "prog"))) return cmdProgram(a);
  }
  if (mode == SWD_BUS) {
    if ((a = word(s, "id")) && atEnd(a)) return cmdSwdId();
    if ((a = word(s, "write"))) return cmdSwdWrite(a, false);
    if ((a = word(s, "half"))) return cmdSwdWrite(a, true);
    if ((a = word(s, "read"))) {
      if (!argument(a, ~0u, &x) || x & 3 || !argument(a, 0x100000, &y) || !y || !atEnd(a)) return put("read <address> <words>\r\n");
      return cmdSwdRead(x, y);
    }
    return put("unknown, ? = help\r\n");
  }
  if (mode == HIZ) return put("unknown, or choose a mode first: m, ? = help\r\n");
  const char *wrong = transaction(s, false);
  if (wrong) {
    put("error at: ");
    put(wrong);
    return put(mode == I2C && !busOpen ? "  (I2C starts with [, ? = help)\r\n" : "  (? = help)\r\n");
  }
  label = nullptr;
  i2cStuck = false;
  transaction(s, true);
  if (mode == I2C) finishRead(false);
  if (label) newline();
}

static void toolsPoll() {
  static char line[200], previous[200];
  static size_t len;
  static char prev;
  static uint8_t escape;  // 1 = after ESC, 2 = inside an arrow key sequence
  while (!menuBaud && Serial.available()) {
    char c = Serial.read();
    bool crlf = c == '\n' && prev == '\r';
    prev = c;
    if (crlf) continue;
    if (escape) {
      if (escape == 1 && (c == '[' || c == 'O')) { escape = 2; continue; }
      bool up = escape == 2 && c == 'A';
      if (escape == 2 && (c < '@' || c > '~')) continue;
      escape = 0;
      if (!up) continue;
      while (len) { put("\b \b"); len--; }  // arrow up: previous line
      strcpy(line, previous);
      len = strlen(line);
      put(line);
    } else if (c == 27) escape = 1;
    else if (c == '\r' || c == '\n') {
      newline();
      if (len >= sizeof line) put("error: line too long\r\n");
      else {
        line[len] = 0;
        if (len && !choosing) strcpy(previous, line);
        runCommand(line);
      }
      len = 0;
      if (menuBaud) break;
      if (choosing) put("Mode> "); else prompt();
    } else if (c == 3) { put("^C\r\n"); len = 0; choosing = false; prompt(); }
    else if (c == '\b' || c == 0x7F) {
      if (len) { len--; put("\b \b"); }
    } else if (len < sizeof line && c >= ' ') {
      Serial.write((const uint8_t *)&c, 1);  // echo
      if (len < sizeof line - 1) line[len] = c;
      len++;  // == sizeof line marks overflow
    }
  }
}

"""A pretend BusPill with an OLED, an EEPROM 24C32, a flash chip and two DS18B20: for the tests and for  buspill.py --demo."""
import math
import re
import struct
import time

MODES = {"hiz": "BusPill", "uart": "UART", "i2c": "I2C", "spi": "SPI", "1wire": "1WIRE", "swd": "SWD"}
FLASH = bytes((i * 7 + (i >> 8)) & 255 for i in range(65536))


# BME280 with the example values of the data sheet: 25.08 °C, 1006.53 hPa
BME = {0xD0: 0x60, 0xA1: 75, **{0xE1 + i: b for i, b in enumerate((0x6A, 1, 0, 0x13, 0x29, 3, 30))},
       **{0x88 + i: b for i, b in enumerate(struct.pack("<HhhH8h", 27504, 26435, -1000, 36477, -10685, 3024, 2855, 140, -7, 15500, -14600, 6000))},
       **{0xF7 + i: b for i, b in enumerate((0x65, 0x5A, 0xC0, 0x7E, 0xED, 0x00, 0x73, 0x00))}}
I2C = (0x20, 0x3C, 0x40, 0x48, 0x50, 0x68, 0x76)
ROMS = ((0x28, 0xFF, 1, 2, 3, 4, 5, 0x62), (0x28, 0xFE, 1, 2, 3, 4, 5, 0x55), (0x3A, 1, 2, 3, 4, 5, 6, 0xA1), (0x2D, 1, 2, 3, 4, 5, 6, 0x9F))


def row(rom): return "".join(f" 0x{b:02X}" for b in rom)


class Chip:
    """An STM32F103C8 behind the SWD pins, with the rules of its flash: unlock, erase first, 16 bit writes."""
    def __init__(self):
        self.flash, self.ram = bytearray(FLASH), {}
        self.keys, self.optkeys, self.awake, self.protected, self.stopped, self.resets = [], [], False, False, False, 0
        self.cr, self.ar, self.sr, self.demcr, self.option = 0x80, 0, 0, 0, 0xA5
        self.debug, self.regs = {0xE0002000: 0x260, 0xE0001000: 0x40000000, 0xE0042004: 0, 0xE000ED30: 0}, list(range(100, 117))  # 6 breakpoints, 4 watchpoints
        self.breaks = -1  # so many more half words are written right

    def read(self, a):
        if self.protected and a >> 12 == 0x1FFFF and a < 0x1FFFF800: return None
        if 0x08000000 <= a < 0x08010000:
            if self.protected: return None
            return int.from_bytes(self.flash[a - 0x08000000:][:4], "little")
        if 0x20000000 <= a < 0x20005000: return self.ram.get(a, 0)
        if a in self.debug: return self.debug[a]
        return {0xE000ED00: 0x411FC231, 0xE0042000: 0x20036410, 0x1FFFF7E0: 0xFFFF0040, 0x4002200C: self.sr, 0x40022010: self.cr,
                0x4002201C: 0x03FFFFFC | self.protected << 1, 0xE000EDF0: 0x01010001 | self.stopped << 17, 0xE000EDFC: self.demcr}.get(a)

    def write(self, a, v, half):
        if 0x08000000 <= a < 0x08010000:
            for k in (0, 2):
                i, new = a + k - 0x08000000, (v >> 8 * k & 0xFFFF).to_bytes(2, "little")
                if not half or not self.cr & 1 or self.cr & 0x80: self.sr |= 4
                elif self.flash[i:i + 2] != b"\xff\xff": self.sr |= 4
                elif self.breaks: self.flash[i:i + 2], self.breaks = new, self.breaks - 1
        elif 0x20000000 <= a < 0x20005000: self.ram[a] = v
        elif a == 0x40022004:
            self.keys.append(v)
            if self.keys == [0x45670123, 0xCDEF89AB]: self.cr &= ~0x80
            assert len(self.keys) <= 2, "keys sent twice"
        elif a == 0x40022008:
            self.optkeys.append(v)
            if self.optkeys == [0x45670123, 0xCDEF89AB]: self.cr |= 0x200
        elif a == 0x4002200C: self.sr &= ~v
        elif a == 0x40022014: self.ar = v
        elif a == 0x40022010:
            if v & 0x80: self.cr, self.keys = 0x80, []; return True
            if self.cr & 0x80: return True
            self.cr = v & ~0x40
            if v & 0x40 and v & 2: i = (self.ar - 0x08000000) & ~1023; self.flash[i:i + 1024] = b"\xff" * 1024
            if v & 0x40 and v & 4: self.flash[:] = b"\xff" * 65536
            if v & 0x40 and v & 0x20 and v & 0x200: self.option = 0xFF
        elif a == 0x1FFFF800:
            assert half and self.cr & 0x210 == 0x210 and self.option == 0xFF
            self.option = v & 0xFF
            if self.option == 0xA5 and self.protected: self.flash[:] = b"\xff" * 65536
        elif a == 0xE000EDFC: self.demcr = v
        elif a == 0xE000EDF4:
            if v >> 16: self.regs[v & 31] = self.debug[0xE000EDF8]
            else: self.debug[0xE000EDF8] = self.regs[v & 31]
        elif a == 0xE000ED30: self.debug[a] &= ~v
        elif a in (0xE000EDF8, 0xE0042004) or 0xE0001000 <= a < 0xE0002000: self.debug[a] = v
        elif 0xE0002000 <= a < 0xE0003000: self.debug[a] = v if a > 0xE0002000 else 0x260 | v & 1
        elif a == 0xE000EDF0: self.stopped = v & 15 in (3, 13)
        elif a == 0xE000ED0C:
            assert v == 0x05FA0004
            self.resets += 1
            self.cr, self.keys, self.optkeys, self.sr = 0x80, [], [], 0
            self.protected, self.stopped = self.option != 0xA5, bool(self.demcr & 1)
        else: return False
        return True

    def run(self, word, rest):
        if word == "id": self.awake = True; return "ID 1BA01477\n"
        if not self.awake: return "error: no target\n"
        numbers = [int(x, 0) for x in rest.split()]
        if word == "read":
            at, n, out = numbers[0], numbers[1], ""
            while n:
                k = min(n, 8 - (at >> 2 & 7))
                row = [self.read(at + 4 * i) for i in range(k)]
                if None in row: return out + "error: target refuses\n"
                out += f"{at:08X}: " + " ".join(f"{w:08X}" for w in row) + "\n"
                at, n = at + 4 * k, n - k
            return out
        if word in ("write", "half"):
            for i, v in enumerate(numbers[1:]):
                if not self.write(numbers[0] + 4 * i, v, word == "half"): return "error: target refuses\n"
            return ""
        return "unknown, ? = help\n"


class FakePort:
    unplugged = False

    def __init__(self, name=""):
        self.out, self.line = bytearray(b"\r\nBusPill 2.4.0  m = mode, ? = help\r\nBusPill> "), b""
        self.mode, self.gen, self.bridge, self.weak = "hiz", "", False, False
        self.rate, self.parity, self.stopbits, self.gps = 300, "N", 1, 0
        self.registers = [215, 482, 0xFF38, 1, 0x41BC, 0, 0, 0] + [0] * 92
        self.written, self.port_bits, self.set_time = {}, 0xFF, None
        self.scratch, self.latch = {rom[1]: 0x7F for rom in ROMS}, 3
        self.chip = Chip()
        self.flash, self.enabled, self.locked, self.worn = bytearray(FLASH), False, 0, None  # worn: address that cannot be written
        self.eeprom, self.ee_page, self.ee_width, self.ee_at, self.ee_busy, self.ee_writes = bytearray(b"\xff" * 4096), 32, 2, 0, 0, 0
        self.sent, self.display, self.start = [], {}, time.monotonic()

    def check(self):
        if self.unplugged:
            import serial
            raise serial.SerialException("gone")

    @property
    def baudrate(self): return self.rate

    @baudrate.setter
    def baudrate(self, rate):
        self.check()
        if self.bridge and rate < 1200:
            self.mode, self.gen, self.weak = "hiz", "", False
            self.out += b"\r\nBusPill 2.4.0  m = mode, ? = help\r\nBusPill> "
        self.rate, self.bridge = rate, rate >= 1200
        self.gps = time.monotonic() if rate == 9600 else 0  # a GPS module, until something is sent

    def slave(self, data):
        """Modbus device 1 with 100 registers; everything else comes back as with TX and RX bridged."""
        import modbus
        unit, function, at, n = data[0], data[1], data[2] << 8 | data[3], data[4] << 8 | data[5]
        if unit != 1: return b""
        if function == 6: self.registers[at], out = n, data[:6]
        elif function == 16:
            self.registers[at:at + n], out = [data[7 + 2 * i] << 8 | data[8 + 2 * i] for i in range(n)], data[:6]
        elif function not in (3, 4) or at + n > 100: out = bytes([1, function | 128, 1 if function not in (3, 4) else 2])
        else: out = bytes([1, function, 2 * n]) + b"".join(r.to_bytes(2, "big") for r in self.registers[at:at + n])
        return out + modbus.crc(out)

    def modem(self, command):
        known = {"AT": "", "ATI": "SIM800 R14.18\r\n", "AT+CSQ": "+CSQ: 19,0\r\n", "AT+CREG?": "+CREG: 0,1\r\n", "AT+COPS?": '+COPS: 0,0,"Demo"\r\n', "AT+CMEE=1": ""}
        end = "+CME ERROR: 10" if "CPIN" in command else "OK" if command in known else "ERROR"
        return f"{command}\r\r\n{known.get(command, '')}\r\n{end}\r\n".encode()

    @property
    def in_waiting(self):
        self.check()
        if self.bridge and self.gps and time.monotonic() > self.gps:
            self.gps = time.monotonic() + 1
            now = time.strftime("%H%M%S", time.gmtime())
            for s in (f"GPGGA,{now}.00,5128.6740,N,00000.0900,W,1,08,1.1,46.9,M,48.0,M,,", f"GPRMC,{now}.00,A,5128.6740,N,00000.0900,W,2.7,84.4,010127,,,A"):
                check = 0
                for c in s.encode(): check ^= c
                self.out += f"${s}*{check:02X}\r\n".encode()
        return len(self.out)

    def read(self, n=1):
        self.check()
        if not self.out:
            time.sleep(0.002)
        data = bytes(self.out[:n])
        del self.out[:n]
        return data

    def reset_input_buffer(self): self.out.clear()
    def close(self): pass

    def write(self, data):
        self.check()
        if self.bridge:
            import modbus
            self.gps = 0
            if data[:2] == b"AT":
                self.out += self.modem(data.decode().strip()) if self.rate == 115200 else b"\xf0\x3c\x80"
                return
            self.out += self.slave(data) if len(data) >= 8 and modbus.crc(data[:-2]) == data[-2:] else data
            return
        for c in data:
            if c == 13:
                line, self.line = self.line.decode(), b""
                assert len(line) < 200
                self.sent.append(line)
                self.out += b"\r\n"
                answer = self.run(line)
                if answer is None:
                    return
                self.out += (answer.replace("\n", "\r\n") + MODES[self.mode] + "> ").encode()
            else:
                self.line += bytes([c])
                self.out.append(c)

    def run(self, s):
        word, _, rest = s.partition(" ")
        t = time.monotonic() - self.start
        if word == "m":
            self.mode, self.gen, self.weak = rest, "", False
            name = "HiZ: all pins off" if rest == "hiz" else MODES[rest]
            pins = {"hiz": "", "uart": "TX PA9  RX PA10  115200 baud 8N1\n", "i2c": "SCL PB6  SDA PB7  weak pull-ups off\n",
                    "spi": "CS PA15  SCK PB3  MISO PB4  MOSI PB5  mode 0\n", "1wire": "Data PB9  weak pull-up off\n", "swd": "SWCLK PB3  SWDIO PB4  reset with a PB8, @ PB8\n"}[rest]
            return f"BusPill 2.4.0, mode {name}\n{pins}PA0 PA1  volts, 3.3 V max   PA0  generator off\n"
        if word == "v":
            a0 = "generator" if self.gen else f"{1650 + 900 * math.sin(t):.0f} mV"
            return f"PA0 {a0}  PA1 {820 + 60 * math.sin(t * 3):.0f} mV\n"
        if word == "G":
            hz, _, shape = rest.partition(" ")
            self.gen = s
            return f"{int(hz)}.00 Hz{' ' + shape if shape.isalpha() else ''} on PA0\n"
        if word == "g": self.gen = ""; return ""
        if word == "f":  # as if PA0 and PA10 were connected
            if not self.gen: return "PA10 no signal\n"
            hz, _, duty = self.gen[2:].partition(" ")
            return f"PA10 {int(hz)}.000 Hz  high {int(duty) if duty.isdigit() else 50}.0 %\n"
        if word in "aA" and self.mode == "hiz": return "pins are off in HiZ, choose a mode with m\n"
        if word in ("a", "A", "@"): return "1\n" if word == "A" else "0\n"
        if self.mode == "swd": return self.chip.run(word, rest)
        if word in ("p", "P"): self.weak = word == "P"; return ""
        if word == "baud": return ""
        if word == "bridge":
            raise AssertionError("the app changes the baud rate instead")
        if self.mode == "i2c" and word == "scan": return "".join(f" 0x{a:02X}  (W 0x{a*2:02X}, R 0x{a*2+1:02X})\n" for a in I2C)
        if self.mode == "1wire":
            if word == "scan": return "".join(row(rom) + "\n" for rom in ROMS)
            if word == "temp": return (f"{row(ROMS[0])}  {21.5 + math.sin(t / 9):.2f} C\n{row(ROMS[1])}  {-3.25 + math.sin(t / 5) / 2:.2f} C\n"
                                       f"{row(ROMS[2])}\n{row(ROMS[3])}\n")
        if self.mode == "spi":
            if word == "flash": return "ID 0xEF 0x40 0x10  64 KB\n"
            if word == "prog":
                at, data = int(rest.split()[0], 0), bytes.fromhex(rest.split()[1])
                assert len(data) <= 64 and (at & 255) + len(data) <= 256
                if self.locked: return "error: flash refuses to write\n"
                for i, b in enumerate(data):
                    if at + i != self.worn: self.flash[at + i] &= b
                return ""
            if word == "dump":
                at, n = map(int, rest.split())
                rows = [f"{at + i:06X}: " + " ".join(f"{self.flash[(at + k) % len(FLASH)]:02X}" for k in range(i, min(i + 16, n))) for i in range(0, n, 16)]
                return "\n".join(rows) + "\n"
        if s and s[0] in "[{]0r\"" and self.mode != "hiz": return self.bus(s)
        return f"error at: {s}  (? = help)\n"

    def spi_end(self, w):
        if w == [6]: self.enabled = not self.locked
        if w[0] in (0x20, 0xD8) and self.enabled:
            n, at = {0x20: 4096, 0xD8: 65536}[w[0]], w[1] << 16 | w[2] << 8 | w[3]
            assert at % n == 0
            self.flash[at:at + n], self.enabled = b"\xff" * n, False

    def is_eeprom(self, address): return 0x50 <= address < 0x50 + max(1, len(self.eeprom) >> 8 * self.ee_width)

    def ee_end(self, w):
        k = self.ee_width
        if w[0] & 1 or len(w) <= k or self.ee_busy: self.ee_busy = max(0, self.ee_busy - 1); return
        self.ee_at = ((w[0] >> 1 & 7) << 8 * k if k == 1 else 0) | int.from_bytes(bytes(w[1:1 + k]), "big")
        page = self.ee_at & -self.ee_page
        for i, b in enumerate(w[1 + k:]): self.eeprom[page | (self.ee_at + i) % self.ee_page] = b  # wraps around like the real one
        if len(w) > 1 + k: self.ee_busy, self.ee_writes = 2, self.ee_writes + 1

    def i2c_read(self, address, n):
        if self.is_eeprom(address): return self.eeprom[self.ee_at:self.ee_at + n]
        w, t = self.written.get(address, [0]), time.monotonic() - self.start
        if address == 0x20: return [self.port_bits] * n
        if address == 0x40: return list(struct.pack(">h", {1: 1234, 2: 3000 << 3}.get(w[0], 0)))  # 12 V, 123.4 mA
        if address == 0x48: return list(struct.pack(">h", int(8000 * (1 + ((self.config[1] if self.config else 0) >> 4 & 3)) + 300 * math.sin(t))))
        if address == 0x68:
            now = time.localtime()
            r = [int(str(v), 16) for v in (now.tm_sec, now.tm_min, now.tm_hour, 1, now.tm_mday, now.tm_mon, now.tm_year % 100)] + [0] * 8
            return (r + [0 if self.set_time else 0x80, 0, 0x17, 0x40])[w[0]:][:n] if w[0] != 15 else [0x80]
        if address == 0x76: return [BME.get(w[0] + i, 0) for i in range(n)]
        return [i & 255 for i in range(n)]

    def ow_read(self, w, n):
        rom, command = w[1:9], w[9:]
        if not command: return [255] * n
        if command[0] == 0xBE:
            from sensors import crc8_maxim
            data = [0x50, 1, 0x4B, 0x46, self.scratch[rom[1]], 0xFF, 0x0C, 0x10]
            return (data + [crc8_maxim(data)])[:n]
        if command[0] == 0xF5:
            b = (self.latch & 1) * 3 | (self.latch >> 1 & 1) * 12
            return [b | (~b & 15) << 4] * n
        if command[0] == 0x5A: self.latch = command[1] & 3; return [0xAA] * n
        if command[0] == 0xF0: return [i & 255 for i in range(n)]
        return [255] * n

    config, words = None, []

    def bus(self, s):
        """Like the firmware: runs the tokens, shows what was sent and received."""
        out, label, i2c, self.words = "", "", self.mode == "i2c", self.words if s[0] not in "[{" else []
        for token in s.split():
            count = re.fullmatch(r"r:(\d+)", token)
            if self.mode == "spi" and token == "]" and self.words: self.spi_end(self.words)
            if i2c and token in "[]" and self.words and self.is_eeprom(self.words[0] >> 1): self.ee_end(self.words)
            if token in "[{":
                out += ("\n" if out else "") + ("START" if i2c else "RESET ok" if self.mode == "1wire" else "CS low")
                label, self.words = "", []
            elif token == "]":
                out += ("\n" if out else "") + ("STOP" if i2c else "CS high") if self.mode != "1wire" else ""
            elif count:
                n = int(count[1])
                data = self.i2c_read(self.words[0] >> 1, n) if i2c else self.ow_read(self.words, n) if self.mode == "1wire" else [self.locked | self.enabled << 1] if self.words == [5] else range(n)
                out += "  RX" + "".join(f" 0x{b & 255:02X}" + (" ACK" if i2c else "") for b in data)
                label = "RX"
            else:
                if label != "TX": out += "  TX"
                label = "TX"
                self.words.append(int(token, 0))
                address = self.words[0] >> 1
                if i2c and len(self.words) > 1:
                    self.written[address] = self.words[1:]
                    if address == 0x20: self.port_bits = self.words[-1]
                    if address == 0x48 and len(self.words) == 4: self.config = self.words[1:]
                    if address == 0x68 and len(self.words) == 9: self.set_time = self.words[2:]
                if self.mode == "1wire" and len(self.words) == 13 and self.words[9] == 0x4E: self.scratch[self.words[2]] = self.words[12]
                out += " " + token + ("" if not i2c else " NACK" if self.ee_busy and self.is_eeprom(address) else " ACK" if address in I2C or self.is_eeprom(address) else " NACK")
        return out.lstrip() + "\n"

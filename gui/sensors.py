"""Common I2C and 1-Wire parts: readings instead of bytes. Formulas are those of the data sheets."""
import datetime
import struct
import time

from device import BusPillError


class Bus:
    """One I2C device."""
    def __init__(self, device, address, log=True):
        self._device, self._address, self._log = device, address, log

    def read(self, write, count):
        got, acknowledged = self._device.i2c_transfer(self._address, write, count, log=self._log)
        if not acknowledged or len(got) != count:
            raise BusPillError("nack")
        return bytes(got)

    def write(self, *data):
        self.read(list(data), 0)


def garbled(wrong):
    if wrong:
        raise BusPillError("garbled")


def crc8(data):  # Sensirion and AHT20
    c = 0xFF
    for b in data:
        c ^= b
        for _ in range(8):
            c = (c << 1 ^ (0x31 if c & 0x80 else 0)) & 0xFF
    return c


def crc8_maxim(data):  # over data and its CRC byte: 0 = good
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = c >> 1 ^ (0x8C if c & 1 else 0)
    return c


def signed(b): return int.from_bytes(b, "big", signed=True)


# --- I2C: f(bus, option) -> [(name, value, unit, digits)]; names are keys of the texts in index.html ---
def bme280(bus, _):
    kind = bus.read([0xD0], 1)[0]
    if kind not in (0x56, 0x57, 0x58, 0x60):
        raise BusPillError("other_chip", f"0x{kind:02X}")
    t1, t2, t3, p1, *p = struct.unpack("<HhhH8h", bus.read([0x88], 24))
    if kind == 0x60:
        bus.write(0xF2, 1)
    bus.write(0xF4, 0x25)  # measure once
    time.sleep(0.015)
    raw = bus.read([0xF7], 8 if kind == 0x60 else 6)
    pressure, temperature = (raw[i] << 12 | raw[i + 1] << 4 | raw[i + 2] >> 4 for i in (0, 3))
    fine = (temperature / 16384 - t1 / 1024) * t2 + (temperature / 131072 - t1 / 8192) ** 2 * t3
    out = [("temperature", fine / 5120, "°C", 2)]
    if kind == 0x60:
        h1 = bus.read([0xA1], 1)[0]
        e = bus.read([0xE1], 7)
        h2, h3, h6 = struct.unpack("<hB", e[:3]) + struct.unpack("b", e[6:])
        h4, h5 = struct.unpack("b", e[3:4])[0] * 16 + (e[4] & 15), struct.unpack("b", e[5:6])[0] * 16 + (e[4] >> 4)
        h = fine - 76800
        h = ((raw[6] << 8 | raw[7]) - (h4 * 64 + h5 / 16384 * h)) * (h2 / 65536 * (1 + h6 / 67108864 * h * (1 + h3 / 67108864 * h)))
        out.append(("humidity", min(100, max(0, h * (1 - h1 * h / 524288))), "%", 1))
    a = fine / 2 - 64000
    b = a * a * p[4] / 32768 + a * p[3] * 2
    b = b / 4 + p[2] * 65536
    a = (1 + (p[1] * a * a / 524288 + p[0] * a) / 524288 / 32768) * p1
    garbled(a == 0)
    v = (1048576 - pressure - b / 4096) * 6250 / a
    v += (p[7] * v * v / 2147483648 + v * p[6] / 32768 + p[5]) / 16
    return out + [("pressure", v / 100, "hPa", 2)]


def sensirion(raw, humidity_offset, humidity_span):
    garbled(crc8(raw[:2]) != raw[2] or crc8(raw[3:5]) != raw[5])
    t, h = (int.from_bytes(raw[i:i + 2], "big") / 65535 for i in (0, 3))
    return [("temperature", -45 + 175 * t, "°C", 2), ("humidity", min(100, max(0, humidity_offset + humidity_span * h)), "%", 1)]


def sht3x(bus, _):
    bus.write(0x24, 0x00)
    time.sleep(0.02)
    return sensirion(bus.read([], 6), 0, 100)


def sht4x(bus, _):
    bus.write(0xFD)
    time.sleep(0.012)
    return sensirion(bus.read([], 6), -6, 125)


def aht20(bus, _):
    if bus.read([], 1)[0] & 0x18 != 0x18:
        bus.write(0xBE, 0x08, 0x00)
        time.sleep(0.01)
    bus.write(0xAC, 0x33, 0x00)
    time.sleep(0.085)
    raw = bus.read([], 7)
    garbled(raw[0] & 0x80 or crc8(raw[:6]) != raw[6])
    h, t = raw[1] << 12 | raw[2] << 4 | raw[3] >> 4, (raw[3] & 15) << 16 | raw[4] << 8 | raw[5]
    return [("temperature", t / 1048576 * 200 - 50, "°C", 2), ("humidity", h / 10485.76, "%", 1)]


def bh1750(bus, _):
    bus.write(0x01)
    bus.write(0x20)
    time.sleep(0.18)
    return [("light", int.from_bytes(bus.read([], 2), "big") / 1.2, "lx", 1)]


def power(volts, shunt_volts, ohms):
    amps = shunt_volts / ohms
    return [("voltage", volts, "V", 3), ("current", amps * 1000, "mA", 1), ("power", volts * amps * 1000, "mW", 1)]


def ina219(bus, ohms):
    bus.write(0x00, 0x39, 0x9F)  # 32 V, 320 mV, continuous: the state after power-on
    time.sleep(0.003)
    return power((int.from_bytes(bus.read([2], 2), "big") >> 3) * 0.004, signed(bus.read([1], 2)) * 1e-5, ohms)


def ina226(bus, ohms):
    if bus.read([0xFE], 2) != b"TI":
        raise BusPillError("other_chip", "INA219?")
    bus.write(0x00, 0x41, 0x27)
    time.sleep(0.004)
    return power(int.from_bytes(bus.read([2], 2), "big") * 0.00125, signed(bus.read([1], 2)) * 2.5e-6, ohms)


def ads1115(bus, _):
    out = []
    for channel in range(4):
        bus.write(0x01, 0xC3 | channel << 4, 0x83)  # one channel against GND, up to 4.096 V, 128 per second
        time.sleep(0.01)
        out.append((f"AIN{channel}", signed(bus.read([0x00], 2)) * 4.096 / 32768, "V", 4))
    return out


def lm75(bus, _):
    return [("temperature", signed(bus.read([0x00], 2)) / 256, "°C", 2)]


def bcd(b): return (b >> 4) * 10 + (b & 15)


def clock(bus, _, with_temperature=True):
    r = bus.read([0x00], 19 if with_temperature else 7)
    hour = bcd(r[2] & 0x3F) if not r[2] & 0x40 else bcd(r[2] & 0x1F) % 12 + (12 if r[2] & 0x20 else 0)
    stopped = r[15] & 0x80 if with_temperature else r[0] & 0x80
    try:
        now = datetime.datetime(2000 + bcd(r[6]), bcd(r[5] & 0x1F), bcd(r[4]), hour, bcd(r[1]), bcd(r[0] & 0x7F))
    except ValueError:
        stopped = True
    out = [("clock", None if stopped else now.strftime("%Y-%m-%d %H:%M:%S"), "", 0)]
    return out + ([("temperature", signed(r[17:19]) / 256, "°C", 2)] if with_temperature else [])


def ds1307(bus, _): return clock(bus, _, False)


def set_clock(bus, with_temperature):
    n = datetime.datetime.now()
    bus.write(0x00, *(int(str(v), 16) for v in (n.second, n.minute, n.hour, n.isoweekday(), n.day, n.month, n.year % 100)))
    if with_temperature:
        bus.write(0x0F, bus.read([0x0F], 1)[0] & 0x7F)  # the time is valid again


def mpu6050(bus, _):
    if bus.read([0x6B], 1)[0] & 0x40:  # asleep after power-on
        bus.write(0x6B, 0x00)
        time.sleep(0.05)
    bus.write(0x1B, 0x00, 0x00)  # 250 degrees per second, 2 g
    v = struct.unpack(">7h", bus.read([0x3B], 14))
    return [(f"accel {a}", v[i] / 16384, "g", 3) for i, a in enumerate("XYZ")] \
        + [(f"gyro {a}", v[4 + i] / 131, "°/s", 1) for i, a in enumerate("XYZ")] + [("temperature", v[3] / 340 + 36.53, "°C", 1)]


def pcf8574(bus, _):
    b = bus.read([], 1)[0]
    return [(f"P{i}", b >> i & 1, "", 0) for i in range(8)]


I2C = {"bme280": bme280, "sht3x": sht3x, "sht4x": sht4x, "aht20": aht20, "bh1750": bh1750, "ina219": ina219, "ina226": ina226,
       "ads1115": ads1115, "lm75": lm75, "ds3231": clock, "ds1307": ds1307, "mpu6050": mpu6050, "pcf8574": pcf8574}


# --- 1-Wire ---
def one_wire(device, rom, write, count):
    """Talks to the device with this number ("28 FF ..."); without a number to the only one on the line."""
    number = [0x55, *bytes.fromhex(rom)] if rom else [0xCC]
    device.ensure("1WIRE")
    tokens = ["["] + [f"0x{b:02X}" for b in [*number, *write]] + ([f"r:{count}"] if count else [])
    got, answered = device.transaction(tokens)
    if not answered or len(got) != count:
        raise BusPillError("nack")
    return bytes(got)


def scratchpad(device, rom):
    raw = one_wire(device, rom, [0xBE], 9)
    garbled(crc8_maxim(raw) or not any(raw))
    return raw


def resolution(device, rom, bits=None):
    """DS18B20: 9 to 12 bits, kept without power. Returns what is set."""
    if bits:
        if bits not in range(9, 13):
            raise BusPillError("range")
        alarm = scratchpad(device, rom)[2:4]
        one_wire(device, rom, [0x4E, *alarm, (bits - 9) << 5 | 0x1F], 0)
        garbled(scratchpad(device, rom)[4] >> 5 & 3 != bits - 9)
        one_wire(device, rom, [0x48], 0)
        time.sleep(0.015)
    return 9 + (scratchpad(device, rom)[4] >> 5 & 3)


def switch(device, rom, on=None):
    """DS2413: on = [A, B] pulls these outputs to GND. Returns what the pins read and which outputs are on."""
    if on is not None:
        value = 0xFC | (not on[0]) | (not on[1]) << 1
        garbled(one_wire(device, rom, [0x5A, value, value ^ 0xFF], 1)[0] != 0xAA)
    b = one_wire(device, rom, [0xF5], 1)[0]
    garbled(b & 15 != ~b >> 4 & 15)
    return {"pins": [b & 1, b >> 2 & 1], "on": [not b & 2, not b & 8]}


MEMORY = {0x2D: 128, 0x23: 512, 0x43: 2560}  # DS2431, DS2433, DS28EC20


def memory(device, rom):
    size = MEMORY.get(bytes.fromhex(rom)[0])
    if not size:
        raise BusPillError("other_chip", rom[:2])
    return list(one_wire(device, rom, [0xF0, 0, 0], size))

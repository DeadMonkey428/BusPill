"""python test_device.py    checks device.py against the simulator; no BusPill needed."""
import os
import re
import socket
import tempfile
import threading
import time

import cli
import gdbserver
from webview.util import parse_file_type

import memory
import modbus
import sensors
import swd
from device import BusPillError, Device, parse_bytes
from simulator import FLASH, FakePort


def fails(code, f, *args):
    try:
        f(*args)
    except BusPillError as e:
        assert e.code == code, e
    else:
        raise AssertionError(f"{code} expected")


def wait(condition, seconds=4):
    end = time.monotonic() + seconds
    while not condition():
        assert time.monotonic() < end, "timeout"
        time.sleep(0.01)


assert parse_bytes('0x1F 31, 0b11 "Hi there" 010') == [31, 31, 3, *b"Hi there", 10]
for bad in ("256", "0xZZ", "-1", "hello", '"open'):
    fails("bytes", parse_bytes, bad)

ports, plugged = [], ["COM1"]
def opener(name):
    ports.append(FakePort())
    return ports[-1]
d = Device(lambda: list(plugged), opener)
wait(lambda: d.status == "connected")
assert d.version == "2.4.0" and d.mode == "HiZ"

# generator starts from HiZ and survives a mode change, pull-ups come back too
assert d.generate(1000, "sine") == {"command": "G 1000 sine", "hz": 1000.0, "shape": "sine"}
assert d.volts()[0] is None
assert d.mode == "HiZ"
d.pin("A", "PB8")
assert d.standby and d.generator  # a mode only for the pin: its bus is not shown as used
d.set_weak("I2C", True)
assert d.i2c_scan() == [0x20, 0x3C, 0x40, 0x48, 0x50, 0x68, 0x76] and not d.standby
assert d.spi_flash() == ([0xEF, 0x40, 0x10], 65536)
assert d.mode == "SPI" and d.generator["shape"] == "sine" and ports[-1].gen == "G 1000 sine"
d.i2c_scan()
assert ports[-1].weak
d.command("g")
assert d.generator is None and isinstance(d.volts()[0], int)

assert d.i2c_transfer(0x3C, [0], 4) == ([0, 1, 2, 3], True)
assert d.i2c_transfer(0x21, [0], 0) == ([], False)
assert len(d.i2c_transfer(0x3C, list(range(256)) * 2, 300)[0]) == 300  # many lines
d.oled(0x3C, "ssd1306", [[255] * 128] * 8)
fails("nack", d.oled, 0x21, "ssd1306", [[0] * 128] * 8)
fails("range", d.i2c_transfer, 0x80, [], 1)

assert d.pin("A", "PB8") == 1 and d.pins == {"PB8": 1}
assert d.spi_transfer([0x9F], 3, False) == [0, 1, 2]
assert d.pins == {}  # the mode change released it
assert d.spi_read(0x1FE, 20) == FLASH[0x1FE:0x1FE + 20]
path = os.path.join(tempfile.mkdtemp(), "flash.bin")
def flash(job=None): return memory.Flash(d, job)
memory.save(d, "spi", flash, 0, 65536, path)
fails("busy", d.command, "v")
wait(lambda: d.job is None, 20)
assert d.job_result["done"] == 65536 and "error" not in d.job_result and open(path, "rb").read() == FLASH

# writing memory chips
def job(f, *args):
    f(d, *args)
    wait(lambda: d.job is None, 30)
    return d.job_result
port = ports[-1]
def image(data):
    with open(path, "wb") as f: f.write(data)
    return path
new = bytes((i * 13 + 3) & 255 for i in range(9000))
assert job(memory.write, "spi", flash, 5000, image(new)) == {"kind": "spi_write", "done": 9000}
assert port.flash == FLASH[:5000] + new + FLASH[14000:]  # the rest of the sectors is still there
port.sent.clear()
assert "error" not in job(memory.write, "spi", flash, 5000, path) and not any("prog" in s or "0x20" in s for s in port.sent)  # nothing to do
assert "error" not in job(memory.write, "spi", flash, 5000, image(bytes(64))) and not any("0x20" in s for s in port.sent) and port.flash[4999:5065] == FLASH[4999:5000] + bytes(64) + new[64:65]
port.locked = 0x1C
assert job(memory.write, "spi", flash, 0, path)["error"] == "mem_locked" and job(memory.erase_flash, 65536)["error"] == "mem_locked"
port.locked = 0
assert job(memory.write, "spi", flash, 65500, path)["error"] == "mem_big"
port.worn = 20
assert (lambda r: (r["error"], r["detail"]))(job(memory.write, "spi", flash, 0, image(b"\x55" * 64))) == ("mem_verify", "0x14")
port.worn = None
memory.write(d, "spi", flash, 0, image(bytes(65536)))
wait(lambda: d.job["done"] > 0)
d.stop()
wait(lambda: d.job is None)
done = d.job_result["done"]
assert d.job_result["error"] == "stopped" and done % 4096 == 0 and port.flash[:done] == bytes(done) and not any(port.flash[i:i + 4096] == b"\xff" * 4096 for i in range(0, 65536, 4096))
assert "error" not in job(memory.erase_flash, 65536) and port.flash == b"\xff" * 65536
fails("range", memory.write, d, "spi", flash, 0, image(b""))
fails("file_read", memory.write, d, "spi", flash, 0, path + "x")
port.flash[:] = FLASH
for kind, (size, page, width) in memory.EEPROMS.items():
    port.eeprom, port.ee_page, port.ee_width = bytearray(b"\xff" * size), page, width
    def eeprom(job=None): return memory.Eeprom(d, 0x50, kind, job)
    data = bytes((i * 7 + (i >> 8) + 1) & 255 for i in range(min(size, 3000) - 5))
    r = job(memory.write, "ee", eeprom, 3, image(data))
    assert "error" not in r and port.eeprom[:len(data) + 4] == b"\xff" * 3 + data + b"\xff", (kind, r)
    assert eeprom().read(1, 20) == port.eeprom[1:21]
port.ee_writes = 0
assert "error" not in job(memory.write, "ee", eeprom, 3, path) and port.ee_writes == 0
assert "error" not in job(memory.save, "ee", eeprom, 0, 3000, path) and open(path, "rb").read() == port.eeprom[:3000]
assert job(memory.save, "ee", eeprom, 65000, 3000, path)["error"] == "range"
assert job(memory.write, "ee", lambda job: memory.Eeprom(d, 0x30, "24c02", job), 0, path)["error"] in ("mem_big", "nack")
port.eeprom, port.ee_page, port.ee_width = bytearray(4096), 32, 2

# frequency
d.command("g")
assert d.measure() is None
d.generate(1234, duty=20)
assert d.measure() == [1234.0, 20.0]
d.version = "2.3.0"
fails("needs_firmware", d.measure)
d.version = "2.4.0"
d.command("g")

temps = d.one_wire(True)
assert len(temps) == 4 and temps[1]["celsius"] < 0 and temps[0]["id"].startswith("28 FF")

# terminal: every byte passes, other commands end it by themselves
d.open_terminal(115200)
d.send(bytes(range(256)))
wait(lambda: d.uart_count == 256)
assert d.bridge and bytes(d.uart) == bytes(range(256))
d.generate(500)
assert not d.bridge and d.mode == "HiZ"
d.open_terminal(9600, "8E1")
assert ports[-1].parity == "E" and ports[-1].baudrate == 9600 and ports[-1].gen
assert modbus.request(1, 3, 0, 10).hex() == "01030000000ac5cd"  # known example
assert modbus.request(17, 6, 1, [3]).hex() == "110600010003" + modbus.crc(bytes.fromhex("110600010003")).hex()
assert modbus.transact(d, 1, 3, 0, 3) == [215, 482, 0xFF38]
assert modbus.transact(d, 1, 6, 10, [-2]) == [] and modbus.transact(d, 1, 6, 11, [24, 0x1818]) == []
assert modbus.transact(d, 1, 4, 10, 3) == [0xFFFE, 24, 0x1818]
fails("mb_refused", modbus.transact, d, 1, 3, 99, 2)
fails("mb_silent", modbus.transact, d, 2, 3, 0, 1, 0.05)
fails("range", modbus.transact, d, 1, 3, 0, 126)
coils = modbus.request(1, 1, 0, 10)
reply = bytes([1, 1, 2, 0b101, 0b10]); reply += modbus.crc(reply)
assert modbus.answer(coils, coils + reply) == [1, 0, 1, 0, 0, 0, 0, 0, 0, 1]  # with echo
done = [modbus.complete(coils, (coils + reply)[:n]) for n in range(len(coils + reply) + 1)]
assert done == [False] * (len(done) - 1) + [True]  # also when the bytes come in one by one
fails("mb_silent", modbus.answer, coils, coils)
fails("mb_garbled", modbus.answer, coils, reply[:-1] + b"?")
fails("mb_other", modbus.answer, modbus.request(2, 1, 0, 10), reply)
fails("range", d.open_terminal, 300)
assert d.i2c_scan() and not d.bridge and d.generator["hz"] == 500
d.command("g")
fails("terminal_closed", d.send, b"x")

fails("line", d.command, "x" * 250)
fails("line", d.command, "v\rA PB8")
fails("device", d.checked, "nonsense")
d.command("m uart")      # by hand
assert d.mode == "UART"
d.all_off()
assert d.mode == "HiZ"

# I2C sensors
def near(got, *want):
    assert len(got) == len(want) and all(abs(g[1] - w) < 0.006 for g, w in zip(got, want)), got
def sensor(kind, address, option=0.1): return sensors.I2C[kind](sensors.Bus(d, address), option)
assert abs(sensor("bme280", 0x76)[2][1] - 1006.53) < 0.01  # the example of the data sheet
near(sensor("bme280", 0x76)[:1], 25.08)
near(sensor("ina219", 0x40), 12, 123.4, 1480.8)
assert [round(r[1]) for r in sensor("ads1115", 0x48)] == [1, 2, 3, 4]
assert sensor("ds3231", 0x68)[0][1] is None  # not set yet
sensors.set_clock(sensors.Bus(d, 0x68), True)
assert sensor("ds3231", 0x68)[0][1].startswith(time.strftime("%Y-%m-%d %H:%M")) and sensor("ds3231", 0x68)[1][1] == 23.25
sensors.Bus(d, 0x20).write(0xA5)
assert [r[1] for r in sensor("pcf8574", 0x20)] == [1, 0, 1, 0, 0, 1, 0, 1]
fails("nack", sensor, "sht3x", 0x44)
fails("other_chip", sensor, "ina226", 0x40)

class Canned:  # answers in order, whatever is asked
    def __init__(self, *answers): self.answers = list(answers)
    def write(self, *data): pass
    def read(self, write, count):
        assert len(self.answers[0]) == count
        return bytes(self.answers.pop(0))
assert sensors.crc8(b"\xBE\xEF") == 0x92  # the example of the SHT3x data sheet
half = [0x80, 0x00, sensors.crc8(b"\x80\x00")] * 2
near(sensors.sht3x(Canned(half), 0), 42.5, 50)
near(sensors.sht4x(Canned(half), 0), 42.5, 56.5)
fails("garbled", sensors.sht3x, Canned([0x80, 0, 0] * 2), 0)
aht = [0x1C, 0x80, 0, 0x06, 0, 0]
near(sensors.aht20(Canned([0x18], aht + [sensors.crc8(aht)]), 0), 25, 50)
near(sensors.bh1750(Canned([0x83, 0x90]), 0), 28066.67)  # the example of the data sheet
near(sensors.lm75(Canned([0xE7, 0x00]), 0), -25)
near(sensors.ina226(Canned(b"TI", [0x25, 0x80], [0x03, 0xE8]), 0.1), 12, 25, 300)
near(sensors.mpu6050(Canned([0x40], [0x40, 0, 0xC0, 0, 0, 0, 0, 0, 0, 131, 0xFF, 125, 0, 0]), 0), 1, -1, 0, 1, -1, 0, 36.53)

# 1-Wire
devices = d.one_wire(False)
assert [x["id"][:2] for x in devices] == ["28", "28", "3A", "2D"] and d.one_wire(True)[2]["celsius"] is None
assert sensors.crc8_maxim(bytes.fromhex("021CB801000000A2")) == 0  # the example of Maxim
assert sensors.resolution(d, devices[1]["id"]) == 12 and sensors.resolution(d, devices[1]["id"], 9) == 9
assert sensors.resolution(d, devices[0]["id"]) == 12
assert sensors.switch(d, devices[2]["id"], [True, False]) == {"pins": [0, 1], "on": [True, False]}
assert sensors.memory(d, devices[3]["id"]) == list(range(128))
fails("other_chip", sensors.memory, d, devices[0]["id"])
d.all_off()

# SWD
chip = ports[-1].chip
info = swd.Swd(d).info()
assert (info["port"], info["core"], info["name"], info["flash"]["size"]) == ("1BA01477", "Cortex-M3", "STM32F103x8/xB", 65536)
assert not chip.resets and not chip.stopped  # looking does not disturb the program
assert swd.Swd(d).read(0x08000003, 6) == FLASH[3:9]
out = os.path.join(os.path.dirname(path), "out.bin")
assert "error" not in job(swd.read_file, 0x08000000, 65536, out) and open(out, "rb").read() == FLASH
firmware = bytes((i * 31 + 5) & 255 for i in range(5001))
open(out, "wb").write(firmware)
assert "error" not in job(swd.write_file, out)
assert chip.flash[:5001] == firmware and chip.flash[5001:5120] == b"\xff" * 119 and chip.flash[5120:] == FLASH[5120:]  # other pages untouched
assert not chip.stopped and chip.cr == 0x80  # runs again, flash locked
def record(kind, address, data):
    r = bytes([len(data), address >> 8, address & 255, kind]) + data
    return ":" + (r + bytes([-sum(r) & 255])).hex() + "\n"
hexfile = out[:-3] + "hex"
open(hexfile, "w").write(record(4, 0, b"\x08\x00") + record(0, 0x2000, b"Hello") + record(0, 0x2005, b"World") + record(0, 0x8001, b"x") + record(1, 0, b""))
assert swd.load_file(hexfile) == {0x08002000: b"HelloWorld", 0x08008001: b"x"}
d.command("m hiz")  # the job itself has to change the mode
assert "error" not in job(swd.write_file, hexfile) and chip.flash[0x2000:0x200B] == b"HelloWorld\xff" and chip.flash[0x8001] == 120
broken = open(hexfile).read().replace("48656c", "48656d")
open(hexfile, "w").write(broken)
fails("file_format", swd.load_file, hexfile)  # wrong check sum
open(out, "wb").write(b"x" * 65537)
assert job(swd.write_file, out)["error"] == "too_big"
open(out, "wb").write(firmware)
chip.breaks = 700
assert job(swd.write_file, out)["error"] == "verify"
chip.breaks = -1
chip.flash[0] = 0
swd.erase(d)
assert chip.flash == b"\xff" * 65536
chip.option, chip.protected = 0, True
assert swd.Swd(d).info()["protected"] and job(swd.write_file, out)["error"] == "protected"
swd.unprotect(d)
assert not chip.protected and "error" not in job(swd.write_file, out)

# gdb server
def packet(data): return b"$" + data + b"#%02x" % (sum(data) & 255)
def ask(data, answers=True):
    gdb.sendall(packet(data))
    got = b""
    while answers and not re.search(rb"\$([^#]*)#..$", got):
        got += gdb.recv(4096)
    return got.partition(b"$")[2][:-3].decode()
said, resets = [], chip.resets
server = threading.Thread(target=gdbserver.serve, args=(d, 0, said.append), daemon=True)
server.start()
wait(lambda: said)
assert re.fullmatch(r"STM32F103x8/xB, ready for gdb on localhost:\d+", said[0]), said
gdb = socket.create_connection(("127.0.0.1", int(said[0].rpartition(":")[2])))
assert "memory-map:read+" in ask(b"qSupported:xmlRegisters=i386") and ask(b"vMustReplyEmpty") == "" and ask(b"?") == "S05"
assert ask(b"qXfer:features:read:target.xml:0,ffb").startswith("l<?xml") and 'length="0x10000"' in ask(b"qXfer:memory-map:read::0,ffb")
assert chip.stopped and chip.resets == resets and chip.debug[0xE0042004] == 0x307
assert ask(b"g") == b"".join(i.to_bytes(4, "little") for i in range(100, 117)).hex() and ask(b"Pf=78563412") == "OK" and ask(b"pf") == "78563412"
assert ask(b"M20000001,5:1122334455") == "OK" and ask(b"m20000000,8") == "0011223344550000" and ask(b"m30000000,4") == "E01"
assert ask(b"Z0,8000102,2") == "OK" and chip.debug[0xE0002008] == 0x88000101 and ask(b"Z1,8000104,2") == "OK" and chip.debug[0xE000200C] == 0x48000105
assert [ask(b"Z1,80002%d0,2" % i) for i in range(5)] == ["OK"] * 4 + ["E0E"] and ask(b"z0,8000102,2") == "OK" and ask(b"Z1,8000240,2") == "OK"  # 6 of them
assert ask(b"Z2,20000004,4") == "OK" and [chip.debug[0xE0001020 + i] for i in (0, 4, 8)] == [0x20000004, 2, 6] and ask(b"Z2,20000003,4") == "E0E"
assert ask(b"Z0,20000002,2") == "OK" and chip.ram[0x20000000] == 0xBE001100 and ask(b"z0,20000002,2") == "OK" and chip.ram[0x20000000] == 0x33221100
assert ask(b"s") == "S05"
def stop():  # a breakpoint, or Ctrl+C in gdb
    ask(b"c", False)
    wait(lambda: not chip.stopped)
    yield
    got = b""
    while b"#" not in got: got += gdb.recv(100)
    yield got.partition(b"$")[2][:3]
waiting = stop(); next(waiting); chip.stopped = True
assert next(waiting) == b"S05"
waiting = stop(); next(waiting); gdb.sendall(b"\x03")
assert next(waiting) == b"S02"
assert ask(b"vFlashErase:08000000,800") == "OK" and ask(b"vFlashWrite:08000000:a}\x03}\x5db") == "OK" and ask(b"vFlashWrite:08000405:xyz") == "OK" and ask(b"vFlashDone") == "OK"
assert chip.flash[:2048] == (b"a#}b" + b"\xff" * 1020) + b"\xff" * 5 + b"xyz" + b"\xff" * 1016 and chip.flash[2048:5001] == firmware[2048:] and chip.cr == 0x80
assert bytes.fromhex(ask(b"qRcmd," + b"bla".hex().encode())).startswith(b"monitor commands") and ask(b"qRcmd," + b"reset halt".hex().encode()) == "OK" and chip.stopped
assert ask(b"vKill;1") == "OK" and not chip.stopped and not any(chip.debug[0xE0002008 + 4 * i] for i in range(6))  # goes on without breakpoints
server.join(3)
assert not server.is_alive()
gdb.close()

# command line
class Same:  # the connected device, which must stay open here
    def __getattr__(self, name): return (lambda: None) if name == "close" else getattr(d, name)
    def __setattr__(self, name, value): setattr(d, name, value)
assert cli.main(["flash", out], Same()) == 0 and chip.flash[:5001] == firmware and cli.main(["info"], Same()) == 0
assert cli.main(["flash", out + "x"], Same()) == 1 and cli.main(["flash"], Same()) == 2 and cli.main(["gdb", "x"], Same()) == 2

# pywebview refuses a file filter it does not like only when the dialog opens
filters = re.findall(r'"([^"]+)"', "".join(re.findall(r"file_types=\((.*?)\)\)\n", open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "buspill.py"), encoding="utf-8").read())))
assert filters and all(parse_file_type(f) for f in filters)

chip.awake = False
fails("swd", swd.Swd(d).word, 0x20000000)
d.all_off()

# unplug and plug in again
ports[-1].unplugged = True
fails("not_connected", d.command, "v")
plugged.clear()
time.sleep(0.8)
assert d.status == "searching"
plugged.append("COM9")
wait(lambda: d.status == "connected" and d.name == "COM9")
d.set_auto(False)
time.sleep(0.8)
assert d.status == "paused"
d.set_auto(True)
wait(lambda: d.status == "connected")
d.close()
print("all tests passed")

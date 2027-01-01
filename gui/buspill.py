"""BusPill control: a window for everything the BusPill command prompt can do.

python buspill.py           connects to a BusPill on USB
python buspill.py --demo    without hardware, with a simulated BusPill
python buspill.py info | flash FILE | gdb [PORT]    without a window, see cli.py
"""
import base64
import functools
import os
import sys

if __name__ == "__main__" and len(sys.argv) > 1 and not sys.argv[1].startswith("-"):  # before webview, which takes time to load
    import cli
    if sys.argv[1] not in cli.COMMANDS:
        sys.argv[1:] = ["flash"]  # prints the usage
    sys.exit(cli.main(sys.argv[1:]))

import webview

import memory
import modbus
import sensors
import swd
from device import BusPillError, Device, parse_bytes

HERE = getattr(sys, "_MEIPASS", os.path.dirname(os.path.abspath(__file__)))  # _MEIPASS: inside the exe


def answer(f):
    """Results and errors reach the page as {"ok": ...} or {"error": code, "detail": text}."""
    @functools.wraps(f)
    def call(self, *args):
        try:
            return {"ok": f(self, *args)}
        except BusPillError as e:
            return {"error": e.code, "detail": e.detail}
        except (ValueError, TypeError) as e:
            return {"error": "range", "detail": str(e)}
    return call


class Api:  # pywebview offers the public methods to the page
    def __init__(self, device):
        self._d = device
        self._window = None

    def poll(self, log_seen, uart_seen):
        d = self._d
        new = min(d.uart_count - uart_seen, len(d.uart))
        uart = bytes(d.uart[-new:]) if new > 0 else b""
        job, result = d.job, d.job_result
        if result and not job:
            d.job_result = None
        return {"status": d.status, "port": d.name, "version": d.version, "mode": d.mode, "standby": d.standby and not d.weak["I2C"], "bridge": d.bridge, "line": d.line,
                "generator": d.generator, "pins": d.pins, "weak": d.weak,
                "log": [e for e in list(d.log) if e[0] > log_seen],
                "uart": base64.b64encode(uart).decode(), "uartCount": uart_seen + len(uart) if new > 0 else d.uart_count,
                "job": job and {k: job[k] for k in ("kind", "done", "total", "phase")}, "jobResult": None if job else result}

    @answer
    def connect(self, on): self._d.set_auto(on)
    @answer
    def raw(self, line):
        if line[:1] not in "GgaA@vi?":
            self._d.standby = False
        self._d.command(line, quiet=70)  # D:60000 is silent for a minute
    @answer
    def stop(self): self._d.stop()
    @answer
    def all_off(self): self._d.all_off()
    @answer
    def generate(self, hz, shape, duty): return self._d.generate(hz, shape, duty)
    @answer
    def generator_off(self): self._d.command("g")
    @answer
    def volts(self): return None if self._d.bridge or self._d.job else self._d.volts()
    @answer
    def pin(self, op, name): return self._d.pin(op, name)
    @answer
    def weak(self, mode, on): self._d.set_weak(mode, on)
    @answer
    def i2c_scan(self): return self._d.i2c_scan()

    @answer
    def i2c_transfer(self, address, text, count):
        read, acknowledged = self._d.i2c_transfer(int(address), parse_bytes(text), int(count))
        return {"read": read, "ack": acknowledged}

    @answer
    def sensor(self, kind, address, option, log):
        with self._d._lock:
            return sensors.I2C[kind](sensors.Bus(self._d, int(address), log), float(option))

    @answer
    def set_clock(self, address, kind):
        with self._d._lock:
            sensors.set_clock(sensors.Bus(self._d, int(address)), kind == "ds3231")

    @answer
    def expander(self, address, value): sensors.Bus(self._d, int(address)).write(int(value))

    @answer
    def oled(self, address, kind, pages): self._d.oled(int(address), kind, pages)
    @answer
    def spi_flash(self): return self._d.spi_flash()
    @answer
    def spi_transfer(self, text, count, duplex): return self._d.spi_transfer(parse_bytes(text), int(count), duplex)
    @answer
    def spi_read(self, address, count): return list(self._d.spi_read(int(address), int(count)))

    def _ask(self, kind, **options):  # a file dialog; None = cancelled
        path = self._window.create_file_dialog(kind, **options)
        return path if isinstance(path, str) or not path else path[0]

    def _chip(self, kind, address):  # an I2C EEPROM, or the SPI flash if kind is empty
        return lambda job=None: memory.Eeprom(self._d, int(address), kind, job) if kind else memory.Flash(self._d, job)

    @answer
    def mem_choose(self):
        path = self._ask(webview.FileDialog.OPEN, file_types=("Binary (*.bin;*.rom;*.img)", "All files (*.*)"))
        return memory.file_info(path) if path else None

    @answer
    def mem_save(self, kind, address, at, count):
        at, count = int(at), int(count)
        path = self._ask(webview.FileDialog.SAVE, save_filename=(kind or "flash") + ".bin")
        if path:
            memory.save(self._d, "ee" if kind else "spi", self._chip(kind, address), at, count, path)

    @answer
    def mem_write(self, kind, address, at, path): memory.write(self._d, "ee" if kind else "spi", self._chip(kind, address), int(at), path)

    @answer
    def ee_read(self, kind, address, at, count):
        with self._d._lock:
            chip, at, count = self._chip(kind, address)(), int(at), int(count)
            if not 0 <= at < at + count <= chip.size:
                raise BusPillError("range")
            return list(chip.read(at, count))

    @answer
    def spi_erase(self):
        with self._d._lock:
            memory.erase_flash(self._d, min(self._d.spi_flash()[1], 1 << 24))

    @answer
    def measure(self, log): return self._d.measure(log)

    @answer
    def save_text(self, name, text):
        path = self._ask(webview.FileDialog.SAVE, save_filename=name)
        if path:
            try:
                with open(path, "w", encoding="utf-8-sig", newline="") as f:  # Excel needs the mark for °C
                    f.write(text)
            except OSError as e:
                raise BusPillError("file", str(e)) from None
        return path

    @answer
    def swd_info(self):
        with self._d._lock:
            return swd.Swd(self._d).info()

    @answer
    def swd_choose(self):
        path = self._ask(webview.FileDialog.OPEN, file_types=("Firmware (*.bin;*.hex;*.ihex)",))
        return swd.file_info(path) if path else None

    @answer
    def swd_write(self, path): swd.write_file(self._d, path)

    @answer
    def swd_read(self, address, count):
        with self._d._lock:
            target = swd.Swd(self._d)
            target.connect()
            return list(target.read(int(address), int(count)))

    @answer
    def swd_save(self, address, count):
        path = self._ask(webview.FileDialog.SAVE, save_filename="firmware.bin")
        if not path:
            return False
        swd.read_file(self._d, int(address), int(count), path)
        return True

    @answer
    def swd_erase(self): swd.erase(self._d)
    @answer
    def swd_unprotect(self): swd.unprotect(self._d)
    @answer
    def swd_restart(self): swd.restart(self._d)

    @answer
    def one_wire(self, temperatures): return self._d.one_wire(temperatures)
    @answer
    def ow_resolution(self, rom, bits): return self._run(sensors.resolution, rom, bits)
    @answer
    def ow_switch(self, rom, on): return self._run(sensors.switch, rom, on)
    @answer
    def ow_memory(self, rom): return self._run(sensors.memory, rom)
    @answer
    def ow_transfer(self, rom, text, count): return list(self._run(sensors.one_wire, rom, parse_bytes(text), int(count)))

    def _run(self, f, *args):
        with self._d._lock:
            return f(self._d, *args)

    @answer
    def terminal(self, baud, form): self._d.open_terminal(baud, form) if baud else self._d.close_terminal()

    @answer
    def send(self, text, ending, as_bytes):
        self._d.send(bytes(parse_bytes(text)) if as_bytes else text.encode("utf-8") + ending.encode())

    @answer
    def modbus(self, baud, form, unit, function, address, data, timeout):
        """data: count to read, or the values to write as text."""
        if function > 4:
            data = [int(v, 0) for v in data.replace(",", " ").split()]
        if self._d.line != (int(baud), form):
            self._d.open_terminal(baud, form)
        return modbus.transact(self._d, int(unit), function, int(address), data if function > 4 else int(data), timeout)


def main():
    demo = "--demo" in sys.argv
    if demo:
        from simulator import FakePort
        device = Device(lambda: ["Demo"], FakePort)
    else:
        device = Device()
    api = Api(device)
    page = os.path.join(HERE, "index.html")
    page += f"?{os.stat(page).st_mtime_ns}"  # WebView2 may show a stored old page after an update otherwise
    window = webview.create_window("BusPill", page, js_api=api, width=1240, height=840,
                                   min_size=(1000, 680), background_color="#14202b")
    api._window = window
    window.events.closed += device.close  # releases all pins
    storage = os.path.join(os.environ.get("LOCALAPPDATA", os.path.expanduser("~")), "BusPill")
    webview.start(private_mode=False, storage_path=storage)
    device.close()


if __name__ == "__main__":
    main()

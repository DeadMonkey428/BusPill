"""Talks to the BusPill command prompt (firmware 2.2 or later) over its USB serial port."""
import re
import threading
import time
from collections import deque

import serial
from serial.tools import list_ports

MODES = ("HiZ", "UART", "I2C", "SPI", "1WIRE", "SWD")
PROMPT = re.compile(rb"(?:^|\n)(BusPill|UART|I2C|SPI|1WIRE|SWD|Mode)> $")
MAX_LINE = 190  # the firmware takes 199 characters


class BusPillError(Exception):
    """code is for the program (see ERRORS in index.html), detail is the text of the device."""
    def __init__(self, code, detail=""):
        super().__init__(f"{code}: {detail}" if detail else code)
        self.code, self.detail = code, detail


def parse_bytes(text):
    """'0x1F 31 0b11 "text"' -> [31, 31, 3, ...], the same syntax as the prompt."""
    out = []
    for quoted, plain in re.findall(r'"([^"]*)"|([^\s,"]+|")', text):
        if quoted:
            out += quoted.encode("utf-8")
            continue
        if not plain:
            continue
        try:
            value = int(plain, 0) if re.match(r"0[xXbB]", plain) else int(plain, 10)
        except ValueError:
            raise BusPillError("bytes", plain) from None
        if not 0 <= value <= 255:
            raise BusPillError("bytes", plain)
        out.append(value)
    return out


def open_port(name):
    port = serial.Serial(baudrate=300, timeout=0.05, write_timeout=3)
    port.port = name
    port.open()
    port.set_buffer_size(rx_size=1 << 20)
    return port


def find_ports():
    return [p.device for p in list_ports.comports() if (p.vid, p.pid) == (0x0483, 0x5740)]


class Device:
    def __init__(self, find=find_ports, opener=open_port):
        self._find, self._opener = find, opener
        self._lock = threading.RLock()
        self._port = None
        self._closing = False
        self._busy = False          # a command is waiting for its answer
        self.auto = True            # connect whenever a BusPill shows up
        self.status = "searching"   # searching, connected, port_busy, old_firmware, paused
        self.name = self.version = ""
        self.log = deque(maxlen=500)
        self._log_count = 0
        self.uart = bytearray()     # received by the terminal
        self.standby = False        # the mode only serves single pins, its bus is not in use
        self.uart_count = 0         # bytes received since the start
        self.weak = {"I2C": False, "1WIRE": False}  # wanted, survives mode changes
        self.job = None
        self._reset_state()
        for target in (self._watch, self._pump):
            threading.Thread(target=target, daemon=True).start()

    def _reset_state(self):
        self.mode = "HiZ"
        self.bridge = False         # terminal open: the port runs at the real baud rate
        self.line = None            # (baud, "8N1") of the terminal
        self.typed_baud = 115200    # from a  baud  command typed by hand
        self.generator = None       # {"command", "hz", "shape"}
        self.pins = {}              # driven outputs: {"PB8": 1}

    # --- connection ---
    def _watch(self):
        while not self._closing:
            try:
                found = self._find()
                if self._port and self.name not in found:
                    self._lost()
                if not self._port and self.auto:
                    self._connect(found)
            except Exception as e:  # keep looking, whatever Windows says while a device comes and goes
                self._note("!", str(e))
            time.sleep(0.7)

    def _connect(self, found):
        status = "searching"
        for name in found:
            try:
                port = self._opener(name)
            except serial.SerialException as e:
                status = "port_busy" if "denied" in str(e).lower() or "PermissionError" in str(e) else status
                continue
            hello = b""
            end = time.monotonic() + 1.5
            try:
                while time.monotonic() < end and not PROMPT.search(hello):
                    hello += port.read(max(1, port.in_waiting))
            except serial.SerialException:
                port.close()
                continue
            version = re.search(rb"BusPill (\d+)\.(\d+)\.(\d+)", hello)
            if not version or tuple(map(int, version.groups()))[:2] < (2, 2):
                if version or b"1 UART 115200" in hello:
                    status = "old_firmware"
                port.close()
                continue
            with self._lock:
                self._reset_state()
                self._port, self.name = port, name
                self.version = version.group(0).decode()[8:]
                self.status = "connected"
            return
        if self.auto:
            self.status = status

    def _lost(self):
        with self._lock:
            port, self._port = self._port, None
            self._reset_state()
            self.status = "searching" if self.auto else "paused"
        try:
            port and port.close()
        except Exception:
            pass

    def set_auto(self, on):
        self.auto = bool(on)
        if on:
            self.status = "searching" if not self._port else self.status
        else:
            self.stop()
            with self._lock:
                self._lost()
                self.status = "paused"

    def close(self):
        self._closing = True
        self.auto = False
        self.stop()
        with self._lock:
            self._lost()  # closing the port switches all pins off

    # --- log ---
    def _note(self, kind, text):
        self._log_count += 1
        self.log.append((self._log_count, kind, text if len(text) < 4000 else text[:4000] + " ..."))

    # --- commands ---
    def _read_until(self, done, quiet):
        """Reads until done(data) is true. quiet = seconds without any data that count as a failure."""
        data, last = b"", time.monotonic()
        while not done(data):
            new = self._port.read(max(1, self._port.in_waiting))
            if new:
                data += new
                last = time.monotonic()
            elif time.monotonic() - last > quiet:
                raise BusPillError("timeout")
        return data

    def command(self, line, quiet=3.0, log=True, job=False):
        """Sends one line, returns the answer without echo and prompt."""
        line = line.strip()
        if self.job and not job:
            raise BusPillError("busy")
        if len(line) > 198 or not line.isascii() or not line.isprintable():
            raise BusPillError("line")
        with self._lock:
            if not self._port:
                raise BusPillError("not_connected")
            try:
                if self.bridge:
                    self.close_terminal()
                if line == "bridge" and self.mode == "UART":
                    self.open_terminal(self.typed_baud)
                    return ""
                self._port.reset_input_buffer()
                if log:
                    self._note(">", line)
                self._busy = True
                self._port.write(line.encode() + b"\r")
                # The echo ends with the first line break; only what follows can be the prompt.
                data = self._read_until(lambda d: b"\r\n" in d and PROMPT.search(b"\n" + d.split(b"\r\n", 1)[1]), quiet)
            except serial.SerialException:
                self._lost()
                raise BusPillError("not_connected") from None
            finally:
                self._busy = False
            answer = b"\n" + data.split(b"\r\n", 1)[1]
            prompt = PROMPT.search(answer)
            text = answer[1:prompt.start(1)].decode("latin-1").replace("\r", "").rstrip("\n")
            self._follow(line, text, prompt.group(1).decode())
            if log and text:
                self._note("<", text)
            return text

    def _follow(self, line, text, prompt):
        """Keeps track of what the device does, also for lines typed by hand."""
        if prompt != "Mode":
            mode = "HiZ" if prompt == "BusPill" else prompt
            if mode != self.mode or ", mode " in text and line != "i":
                self.mode, self.generator, self.pins = mode, None, {}
        made = re.search(r"([\d.]+) Hz ?(\w*) on PA0", text)
        if made:
            self.generator = {"command": line, "hz": float(made.group(1)), "shape": made.group(2) or "square"}
            self.pins.pop("PA0", None)
        elif line == "g":
            self.generator = None
        pin = re.fullmatch(r"([aA@])\s+[pP]([abAB]\d+)", line)
        if pin and text in "01" and text:
            name = "P" + pin.group(2).upper()
            if pin.group(1) == "@":
                self.pins.pop(name, None)
            else:
                self.pins[name] = int(text)
        baud = re.fullmatch(r"baud\s+(\d+)", line)
        if baud and not text:
            self.typed_baud = int(baud.group(1))
        if line in ("p", "P") and self.mode in self.weak:
            self.weak[self.mode] = line == "P"

    def checked(self, line, **kw):
        """Like command(), but an error message of the device becomes an exception."""
        text = self.command(line, **kw)
        bad = re.search(r"error.*|^(unknown|no device|no flash|timeout|pins? |baud 1200|G <|dump <).*", text)
        if bad:
            raise BusPillError("device", bad.group(0))
        return text

    def ensure(self, mode, job=False):
        """Changes the mode if needed and brings back generator and pull-ups, which a change switches off."""
        with self._lock:
            self.standby = False
            if self.mode == mode and not self.bridge:
                return
            if self.bridge:
                self.close_terminal()
                if self.mode == mode:
                    return
            generator = self.generator
            self.checked("m " + mode.lower(), job=job)
            if self.weak.get(mode):
                self.command("P", job=job)
            if generator:
                self.checked(generator["command"], job=job)

    def stop(self):
        """Ctrl+C for a running command, from another thread."""
        if self.job:
            self.job["cancel"] = True
        if self._busy and self._port:
            try:
                self._port.write(b"\x03")
            except serial.SerialException:
                pass

    def all_off(self):
        with self._lock:
            self.command("m hiz")

    # --- generator, pins, voltage ---
    def generate(self, hz, shape="square", duty=50):
        with self._lock:
            if self.bridge:
                self.close_terminal()
            self.checked(f"G {int(hz)} " + (str(int(duty)) if shape == "square" else shape))
            return self.generator

    def volts(self):
        """Millivolts at PA0 and PA1; None for PA0 while the generator uses it."""
        text = self.command("v", log=False)
        found = re.search(r"PA0 (?:(\d+) mV|generator)  PA1 (\d+) mV", text)
        if not found:
            raise BusPillError("device", text)
        return [found.group(1) and int(found.group(1)), int(found.group(2))]

    def pin(self, op, name):
        with self._lock:
            if self.mode == "HiZ" and op != "@":
                self.ensure("SPI" if name in ("PB6", "PB7") else "I2C")
                self.standby = self.mode == "I2C"  # SPI really drives its pins
            return int(self.checked(f"{op} {name}"))

    # --- buses ---
    def transaction(self, tokens, log=True, job=False):
        """Sends bus syntax, split over several lines if it is long. Returns (read bytes, all written ones acknowledged)."""
        lines, text = [""], ""
        for t in tokens:
            if len(lines[-1]) + len(t) + 1 > MAX_LINE:
                lines.append("")
            lines[-1] = (lines[-1] + " " + t).strip()
        try:
            for line in lines:
                text += self.command(line, log=log, job=job) + "\n"
                if "error" in text:
                    raise BusPillError("device", text[text.index("error"):].strip())
        except BusPillError as e:
            if e.code == "timeout":
                self._lost()
            raise
        read, label, acknowledged = [], "", True
        for word in text.split():
            if word in ("TX", "RX", "START", "STOP", "CS", "RESET"):
                label = word
            elif word == "NACK" and label == "TX":
                acknowledged = False
            elif word == "device" and label == "RESET":  # no device
                acknowledged = False
            elif label == "RX" and re.match(r"0x[0-9A-F]{2}", word):
                read.append(int(word[2:4], 16))
        return read, acknowledged

    def i2c_scan(self):
        self.ensure("I2C")
        return [int(a, 16) for a in re.findall(r"^ 0x(..)  \(W", self.checked("scan"), re.M)]

    def i2c_transfer(self, address, write, count, log=True):
        if not 0 <= address <= 0x7F or not 0 <= count <= 4096:
            raise BusPillError("range")
        self.ensure("I2C")
        tokens = []
        if write or not count:
            tokens += ["[", f"0x{address << 1:02X}"] + [f"0x{b:02X}" for b in write]
        if count:
            tokens += ["[", f"0x{address << 1 | 1:02X}", f"r:{count}"]
        return self.transaction(tokens + ["]"], log=log)

    def oled(self, address, kind, pages):
        """Shows a picture on an SSD1306 or SH1106. pages: 8 (or 4) rows of 128 bytes, lowest bit on top."""
        small = kind == "ssd1306-32"
        setup = [0x00, 0xAE, 0xD5, 0x80, 0xA8, 0x1F if small else 0x3F, 0xD3, 0x00, 0x40, 0x8D, 0x14, 0x20, 0x02, 0xA1,
                 0xC8, 0xDA, 0x02 if small else 0x12, 0x81, 0x7F, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6]
        column = 2 if kind == "sh1106" else 0
        with self._lock:
            if not self.i2c_transfer(address, setup, 0)[1]:
                raise BusPillError("nack")
            for number, page in enumerate(pages[:4 if small else 8]):
                self.i2c_transfer(address, [0x00, 0xB0 + number, column, 0x10], 0, log=False)
                for at in range(0, 128, 32):
                    if not self.i2c_transfer(address, [0x40] + page[at:at + 32], 0, log=False)[1]:
                        raise BusPillError("nack")
            self.i2c_transfer(address, [0x00, 0xAF], 0)

    def spi_transfer(self, write, count, duplex):
        if not 0 <= count <= 4096:
            raise BusPillError("range")
        self.ensure("SPI")
        return self.transaction(["{" if duplex else "["] + [f"0x{b:02X}" for b in write]
                                + ([f"r:{count}"] if count else []) + ["]"])[0]

    def spi_flash(self):
        """(ID bytes, size in bytes or 0 if unknown)"""
        self.ensure("SPI")
        text = self.checked("flash")
        size = re.search(r"(\d+) KB", text)
        return [int(b, 16) for b in re.findall(r"0x(..)", text)], int(size.group(1)) * 1024 if size else 0

    def spi_read(self, address, count, job=False):
        if not (0 <= address <= 0xFFFFFF and 0 < count <= 0x1000000):
            raise BusPillError("range")
        if not job:
            self.ensure("SPI")
        text = self.command(f"dump {address} {count}", log=not job, job=job)
        data = bytes(int(b, 16) for row in text.split("\n") for b in row.partition(":")[2].split())
        if len(data) != count:
            raise BusPillError("stopped" if "stopped" in text else "incomplete")
        return data

    def save_flash(self, address, count, path):
        """Reads the flash into a file, in the background. Progress is in self.job."""
        if self.job:
            raise BusPillError("busy")
        if not (0 <= address and 0 < count and address + count <= 0x1000000):
            raise BusPillError("range")
        self.ensure("SPI")

        def work(job):
            with open(path, "wb") as f:
                while job["done"] < count:
                    if job["cancel"]:
                        raise BusPillError("stopped")
                    n = min(4096, count - job["done"])
                    f.write(self.spi_read(address + job["done"], n, job=True))
                    job["done"] += n
        self.start_job("spi_read", count, work, path=path)

    def start_job(self, kind, total, work, **about):
        """Runs work(job) in the background. Progress is in self.job, the end in self.job_result."""
        with self._lock:
            if self.job:
                raise BusPillError("busy")
            job = self.job = {"kind": kind, "done": 0, "total": total, "cancel": False, "phase": ""}

        def run():
            result = {"kind": kind, **about}
            try:
                work(job)
            except BusPillError as e:
                result |= {"error": e.code, "detail": e.detail}
            except OSError as e:
                result |= {"error": "file", "detail": str(e)}
            except Exception as e:  # a bug must not block the app for good
                result |= {"error": "device", "detail": repr(e)}
            self.job_result = result | {"done": job["done"]}
            self.job = None
        threading.Thread(target=run, daemon=True).start()

    job_result = None

    def one_wire(self, temperatures):
        """[{"id": "28 FF ...", "celsius": 21.56 or None}]"""
        self.ensure("1WIRE")
        text = self.command("temp" if temperatures else "scan")
        if text.startswith("no device"):
            return []
        if "error:" in text or "stopped" in text:
            raise BusPillError("device", text)
        out = []
        for row in text.split("\n"):
            number = re.match(r"((?: 0x..){8})(?:  (-?\d+\.\d+) C)?", row)
            if number:
                out.append({"id": number.group(1).replace(" 0x", " ").strip(),
                            "celsius": float(number.group(2)) if number.group(2) else None})
        return out

    def set_weak(self, mode, on):
        self.ensure(mode)
        self.command("P" if on else "p")

    # --- UART terminal: the bridge of the prompt ---
    def open_terminal(self, baud, form="8N1"):
        """At 1200 baud and up the firmware passes everything through, in the format of the port."""
        baud = int(baud)
        if not 1200 <= baud <= 2000000 or form not in ("8N1", "8E1", "8O1", "8N2"):
            raise BusPillError("range")
        with self._lock:
            if not self._port:
                raise BusPillError("not_connected")
            if self.job:
                raise BusPillError("busy")
            if not self.bridge:
                self.ensure("HiZ")  # lets go of the pins of other modes
            self._note(">", f"terminal {baud} baud {form}")
            self._set_line(baud, form)
            self._port.reset_input_buffer()
            self.bridge, self.mode, self.line, self.pins = True, "UART", (baud, form), {}

    def _set_line(self, baud, form):
        try:
            self._port.baudrate = baud  # first: at 300 baud a new parity would stop the generator
            self._port.parity, self._port.stopbits = form[1], int(form[2])
        except (serial.SerialException, OSError):
            self._lost()
            raise BusPillError("not_connected") from None
        time.sleep(0.02)

    def close_terminal(self):
        with self._lock:
            if not self.bridge:
                return
            generator = self.generator
            self._note(">", "terminal closed")
            self._set_line(300, "8N1")
            self.bridge, self.mode, self.line, self.generator, self.pins = False, "HiZ", None, None, {}
            try:
                self._read_until(re.compile(rb"BusPill \d+\.\d+\.\d+ .*\r\nBusPill> $").search, 3)
            except serial.SerialException:
                self._lost()
                raise BusPillError("not_connected") from None
            if generator:
                self.checked(generator["command"])

    def send(self, data):
        data = bytes(data)
        for at in range(0, len(data), 64):  # small parts, so that receiving goes on
            with self._lock:
                self._transfer(data[at:at + 64])

    def exchange(self, data, done, timeout):
        """Sends and returns what comes back until done(answer), or until nothing came for timeout seconds."""
        with self._lock:
            self._transfer(b"")
            self._note(">", data.hex(" ").upper())
            got = self._transfer(data)
            end = time.monotonic() + len(data) * 11 / self.line[0] + timeout
            while not done(got) and time.monotonic() < end and len(got) < 600:
                new = self._transfer(b"")
                if new:
                    got += new
                    end = max(end, time.monotonic() + 0.1)
                else:
                    time.sleep(0.002)
            self._note("<", got.hex(" ").upper() or "-")
            return got

    def _transfer(self, data):
        if not self.bridge:
            raise BusPillError("terminal_closed")
        try:
            if data:
                self._port.write(data)
            return self._receive()
        except (serial.SerialException, OSError):
            self._lost()
            raise BusPillError("not_connected") from None

    def _receive(self):
        new = self._port.read(self._port.in_waiting) if self._port.in_waiting else b""
        self.uart += new
        self.uart_count += len(new)
        del self.uart[:-(1 << 20)]
        return new

    def _pump(self):
        while not self._closing:
            new = b""
            if self.bridge:
                with self._lock:
                    try:
                        if self.bridge:
                            new = self._receive()
                    except (serial.SerialException, OSError):
                        self._lost()
            time.sleep(0.002 if new else 0.02)

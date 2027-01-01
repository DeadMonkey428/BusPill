"""GDB server on top of swd.py: lets gdb, PlatformIO and VS Code debug a Cortex-M chip through the BusPill."""
import socket
import struct
import time

import swd
from device import BusPillError
from swd import AIRCR, DEMCR, DHCSR

DCRSR, DCRDR, DFSR, DBGMCU = 0xE000EDF4, 0xE000EDF8, 0xE000ED30, 0xE0042004
FPB, DWT = 0xE0002000, 0xE0001000
RUN, HALT, STEP = 0xA05F0001, 0xA05F0003, 0xA05F000D  # a step leaves interrupts out, otherwise it ends up in one all the time
WATCH = {2: (6, "watch"), 3: (5, "rwatch"), 4: (7, "awatch")}
REGS = [f"r{i}" for i in range(13)] + ["sp", "lr", "pc", "xpsr"]
TARGET = '<?xml version="1.0"?><!DOCTYPE target SYSTEM "gdb-target.dtd"><target><architecture>arm</architecture><feature name="org.gnu.gdb.arm.m-profile">' + "".join(
    f'<reg name="{r}" bitsize="32"' + {"sp": ' type="data_ptr"', "pc": ' type="code_ptr"'}.get(r, "") + "/>" for r in REGS) + "</feature></target>"


class Session:
    def __init__(self, device, sock, log=print):
        self.swd, self.sock, self.log = swd.Swd(device), sock, log
        self.buffer, self.ack, self.running, self.asked = b"", True, False, False
        self.points, self.soft, self.erased, self.new, self.left = {}, {}, set(), {}, False

    # --- the chip ---
    def attach(self):
        info = self.swd.info()
        if info["protected"]:
            raise BusPillError("protected")
        self.flash = info["flash"]
        self.swd.write(DHCSR, HALT)
        self.swd.write(DEMCR, 0x01000000)
        if self.flash:
            self.swd.write(DBGMCU, self.swd.word(DBGMCU) | 0x307)  # clocks stay on in sleep, watchdogs stop with the processor
        control = self.swd.word(FPB)
        self.fpb2, self.codes = control >> 28 == 1, control >> 4 & 15 | control >> 8 & 0x70
        self.datas = self.swd.word(DWT) >> 28
        self.clear()
        self.swd.write(FPB, 3)
        return info

    def clear(self):
        """Also removes what an earlier session may have left."""
        for i in range(self.codes):
            self.swd.write(FPB + 8 + 4 * i, 0)
        for i in range(self.datas):
            self.swd.write(DWT + 0x28 + 16 * i, 0)
        self.points = {}

    def detach(self):
        """The program goes on without the debugger."""
        if self.left:
            return
        self.left = True
        if not self.swd.word(DHCSR) & 1 << 17:
            self.swd.write(DHCSR, HALT)
        for address in list(self.soft):
            self.point(False, 0, address, 2)
        self.clear()
        self.swd.write(DEMCR, 0)
        self.swd.write(DHCSR, 0xA05F0000)

    def register(self, n, value=None):
        if value is not None:
            self.swd.write(DCRDR, value)
        self.swd.write(DCRSR, n | (value is not None) << 16)
        return self.swd.word(DCRDR)

    def store(self, address, data):
        """Any address and length, although SWD writes whole words here."""
        first, last = address & ~3, (address + len(data) + 3) & ~3
        whole = bytearray(data)
        if first != address or last != address + len(data):
            whole = bytearray(self.swd.read(first, last - first))
            whole[address - first:address - first + len(data)] = data
        self.swd.write(first, *struct.unpack(f"<{len(whole) // 4}I", whole))

    def point(self, on, kind, address, size):
        """Breakpoints (0, 1) and watchpoints (2 to 4). False: none left."""
        key = (kind > 1 and kind, address, kind > 1 and size)
        if kind == 0 and address >= 0x20000000:  # code in RAM: an instruction that stops
            if on and address not in self.soft:
                self.soft[address] = self.swd.read(address, 2)
                self.store(address, b"\x00\xbe")
            elif not on and address in self.soft:
                self.store(address, self.soft.pop(address))
            return True
        if on == (key in self.points):
            return True
        if on:
            if kind < 2 and address >= 0x20000000 and not self.fpb2:
                return False
            base = FPB + 8 if kind < 2 else DWT + 0x20
            free = [a for a in (base + (4 if kind < 2 else 16) * i for i in range(self.codes if kind < 2 else self.datas)) if a not in self.points.values()]
            if not free or kind > 1 and (size not in (1, 2, 4) or address % size):
                return False
            self.points[key] = free[0]
            if kind < 2:
                self.swd.write(free[0], address | 1 if self.fpb2 else address & 0x1FFFFFFC | (2 if address & 2 else 1) << 30 | 1)
            else:
                self.swd.write(free[0], address, size.bit_length() - 1, WATCH[kind][0])
        else:
            at = self.points.pop(key)
            self.swd.write(at if kind < 2 else at + 8, 0)
        return True

    def go(self, command):
        self.swd.write(DFSR, 0x1F)
        self.swd.write(DHCSR, command)
        self.running, self.asked = True, False

    def why(self):
        """The stop reply, or None while the program runs."""
        if not self.swd.word(DHCSR) & 1 << 17:
            return None
        self.running = False
        self.swd.write(DHCSR, HALT)
        reason = self.swd.word(DFSR)
        if reason & 4:
            for (kind, address, _), at in self.points.items():
                if kind and self.swd.word(at + 8) & 1 << 24:
                    return f"T05{WATCH[kind][1]}:{address:x};"
        return "S02" if self.asked and not reason & 0x1E else "S05"

    def program(self):
        """Erases and writes what gdb has sent, then verifies."""
        size = self.flash["page"]
        todo = swd.pages(self.new, self.flash)
        for page in self.erased:
            todo.setdefault(page, b"\xff" * size)
        self.erased, self.new = set(), {}
        self.swd.halt_after_reset()
        self.swd.unlock()
        try:
            for address, data in sorted(todo.items()):
                self.swd.erase_page(address)
                self.swd.program(address, data)
        finally:
            self.swd.lock()
        for address, data in todo.items():
            if self.swd.read(address, size) != data:
                raise BusPillError("verify", f"{address:#010x}")
        self.log(f"{len(todo) * size // 1024} KB written and verified")

    # --- the protocol ---
    def send(self, text):
        data = text.encode("latin-1")
        self.sock.sendall(b"$" + data + b"#%02x" % (sum(data) & 255))

    def packet(self):
        """The next packet, b"\\x03" for Ctrl+C, None while nothing has come yet."""
        while True:
            self.buffer = self.buffer.lstrip(b"+-")
            if self.buffer[:1] == b"\x03":
                self.buffer = self.buffer[1:]
                return b"\x03"
            start = self.buffer.find(b"$")
            end = self.buffer.find(b"#", start)
            if start >= 0 and 0 <= end <= len(self.buffer) - 3:
                data, check, self.buffer = self.buffer[start + 1:end], self.buffer[end + 1:end + 3], self.buffer[end + 3:]
                good = check.lower() == b"%02x" % (sum(data) & 255)
                if self.ack:
                    self.sock.sendall(b"+" if good else b"-")
                if good:
                    return data
                continue
            self.sock.settimeout(0.03 if self.running else None)
            try:
                new = self.sock.recv(1 << 16)
            except TimeoutError:
                return None
            if not new:
                raise ConnectionError
            self.buffer += new

    def serve(self):
        """Until gdb leaves."""
        try:
            while True:
                data = self.packet()
                if self.running:
                    if data == b"\x03":
                        self.asked = True
                        self.swd.write(DHCSR, HALT)
                    state = self.why()
                    if state:
                        self.send(state)
                    continue
                if data == b"\x03":
                    continue
                if data[:1] == b"k":
                    return
                try:
                    reply = self.answer(data)
                except BusPillError as e:
                    if e.code not in ("swd", "verify", "too_big", "flash_refused", "range"):
                        raise
                    self.log(f"{data[:30].decode('latin-1')}: {e}")
                    reply = "E01"
                except (ValueError, IndexError, struct.error):
                    reply = "E02"
                if reply is not None:
                    self.send(reply)
                if data == b"QStartNoAckMode":
                    self.ack = False
                if self.left:
                    return
        except ConnectionError:
            pass
        finally:
            self.detach()

    def answer(self, data):
        if data.startswith(b"vFlashWrite:"):
            address, _, raw = data[12:].partition(b":")
            out, i = bytearray(), 0
            while i < len(raw):  # } escapes the next byte
                if raw[i] == 0x7D:
                    i += 1
                    out.append(raw[i] ^ 0x20)
                else:
                    out.append(raw[i])
                i += 1
            self.new[int(address, 16)] = bytes(out)
            return "OK"
        text = data.decode("latin-1")
        kind, rest = text[:1], text[1:]
        if text.startswith("qSupported"):
            return "PacketSize=1000;QStartNoAckMode+;qXfer:features:read+" + (";qXfer:memory-map:read+" if self.flash else "")
        if text.startswith("qXfer:"):
            page = TARGET
            if text.startswith("qXfer:memory-map:read"):
                f = self.flash
                page = (f'<?xml version="1.0"?><!DOCTYPE memory-map PUBLIC "+//IDN gnu.org//DTD GDB Memory Map V1.0//EN" "http://sourceware.org/gdb/gdb-memory-map.dtd"><memory-map>'
                        f'<memory type="flash" start="{f["address"]:#x}" length="{f["size"]:#x}"><property name="blocksize">{f["page"]:#x}</property></memory>'
                        f'<memory type="ram" start="0x0" length="{f["address"]:#x}"/><memory type="ram" start="0x1ffff000" length="0xe0001000"/></memory-map>')
            at, n = (int(x, 16) for x in text.rpartition(":")[2].split(","))
            return ("m" if at + n < len(page) else "l") + page[at:at + n]
        if text.startswith("qRcmd,"):
            return self.monitor(bytes.fromhex(text[6:]).decode("latin-1").split())
        if text.startswith("vFlashErase:"):
            address, count = (int(x, 16) for x in text[12:].split(","))
            self.erased |= set(range(address, address + count, self.flash["page"]))
            return "OK"
        if text == "vFlashDone":
            self.program()
            return "OK"
        fixed = {"?": "S05", "!": "OK", "QStartNoAckMode": "OK", "qAttached": "1", "qC": "QC1", "qfThreadInfo": "m1", "qsThreadInfo": "l"}
        if text in fixed:
            return fixed[text]
        if kind in "HT":
            return "OK"
        if kind == "D" or text.startswith("vKill"):  # before the answer: PlatformIO stops this program right after it
            self.detach()
            return "OK"
        if kind == "g":
            return struct.pack("<17I", *(self.register(i) for i in range(17))).hex()
        if kind == "G":
            for i, v in enumerate(struct.unpack("<17I", bytes.fromhex(rest)[:68])):
                self.register(i, v)
            return "OK"
        if kind == "p":
            return struct.pack("<I", self.register(int(rest, 16))).hex() if int(rest, 16) < 17 else "E01"
        if kind == "P":
            n, _, v = rest.partition("=")
            self.register(int(n, 16), struct.unpack("<I", bytes.fromhex(v))[0])
            return "OK"
        if kind == "m":
            address, count = (int(x, 16) for x in rest.split(","))
            return b"".join(self.swd.read(address + i, min(1024, count - i)) for i in range(0, min(count, 2000), 1024)).hex()
        if kind == "M":
            where, _, values = rest.partition(":")
            self.store(int(where.split(",")[0], 16), bytes.fromhex(values))
            return "OK"
        if kind in "cs":
            if rest:
                self.register(15, int(rest, 16))
            self.go(RUN if kind == "c" else STEP)
            return None
        if kind in "zZ" and rest[:1] in tuple("01234"):
            what, address, size = (int(x, 16) for x in rest.split(";")[0].split(","))
            return "OK" if self.point(kind == "Z", what, address, size) else "E0E"
        return ""

    def monitor(self, words):
        if words in (["init"], ["halt"]):
            return "OK"
        if words[:1] == ["reset"] and words[1:] in ([], ["run"], ["halt"], ["init"]):
            self.swd.halt_after_reset()  # without halt the same: gdb decides when the program runs
            return "OK"
        return "monitor commands: init, halt, reset [halt]\n".encode().hex()


def serve(device, port=3333, log=print, wanted=lambda: True):
    """One debug session. Gives up waiting for gdb when wanted() is false. The line with "ready" is what PlatformIO waits for."""
    with socket.socket() as server:
        if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            server.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        server.bind(("127.0.0.1", port))
        server.listen(1)
        session = Session(device, None, log)
        info = session.attach()
        log(f"{info['name'] or info['core']}, ready for gdb on localhost:{server.getsockname()[1]}")
        server.settimeout(0.5)
        while not session.sock:
            try:
                session.sock = server.accept()[0]
            except TimeoutError:
                if not wanted():
                    return session.detach()
    with session.sock:
        session.sock.settimeout(None)
        session.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        session.serve()

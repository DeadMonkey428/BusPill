"""Programs ARM Cortex-M chips over SWD. The BusPill only moves words; everything else is here.
Writing flash: STM32F1 (PM0075). Identifying and reading memory: most Cortex-M chips."""
import os
import struct
import time

from device import BusPillError

CPUID, DHCSR, DEMCR, AIRCR = 0xE000ED00, 0xE000EDF0, 0xE000EDFC, 0xE000ED0C
CORES = {0xC20: "Cortex-M0", 0xC60: "Cortex-M0+", 0xC23: "Cortex-M3", 0xC24: "Cortex-M4", 0xC27: "Cortex-M7", 0xD20: "Cortex-M23", 0xD21: "Cortex-M33"}
F1 = {0x412: ("STM32F103x4/x6", 1024, 32), 0x410: ("STM32F103x8/xB", 1024, 128), 0x414: ("STM32F103xC/xD/xE", 2048, 512),
      0x418: ("STM32F105/F107", 2048, 256), 0x420: ("STM32F100x4-xB", 1024, 128), 0x428: ("STM32F100xC-xE", 2048, 512)}  # page, largest size in KB
OTHERS = {0x444: "STM32F03x", 0x445: "STM32F04x/F070x6", 0x440: "STM32F05x/F030x8", 0x448: "STM32F07x", 0x442: "STM32F09x", 0x411: "STM32F2",
          0x422: "STM32F30x", 0x438: "STM32F334", 0x413: "STM32F405/F407", 0x419: "STM32F42x/F43x", 0x423: "STM32F401xB/xC", 0x433: "STM32F401xD/xE",
          0x431: "STM32F411", 0x430: "STM32F103xF/xG", 0x466: "STM32G03x/G04x", 0x460: "STM32G07x/G08x", 0x468: "STM32G43x/G44x", 0x469: "STM32G47x/G48x",
          0x415: "STM32L47x/L48x", 0x435: "STM32L43x/L44x", 0x417: "STM32L05x/L06x", 0x449: "STM32F74x/F75x", 0x451: "STM32F76x/F77x", 0x450: "STM32H74x/H75x"}

FLASH = 0x08000000
KEYR, OPTKEYR, SR, CR, AR, OBR = (0x40022000 + i for i in (4, 8, 0x0C, 0x10, 0x14, 0x1C))
PG, PER, MER, OPTPG, OPTER, STRT, LOCK, OPTWRE = 1, 2, 4, 0x10, 0x20, 0x40, 0x80, 0x200
KEYS = 0x45670123, 0xCDEF89AB


class Swd:
    def __init__(self, device, job=None):
        self.device, self.job = device, job
        if device.version and tuple(map(int, device.version.split(".")[:2])) < (2, 3):
            raise BusPillError("needs_firmware")
        device.ensure("SWD", job=bool(job))

    def line(self, text, log=False):
        if self.job and self.job["cancel"]:
            raise BusPillError("stopped")
        answer = self.device.command(text, log=log, job=bool(self.job))
        if "error" in answer or answer.startswith(("unknown", "write <", "read <")):
            raise BusPillError("swd", answer.split("error: ")[-1])
        return answer

    # --- memory ---
    def words(self, address, count):
        out = [int(w, 16) for row in self.line(f"read {address:#x} {count}").split("\n") for w in row.partition(":")[2].split()]
        if len(out) != count:
            raise BusPillError("incomplete")
        return out

    def word(self, address): return self.words(address, 1)[0]

    def write(self, address, *words, half=False):
        for i in range(0, len(words), 16):
            self.line(f"{'half' if half else 'write'} {address + 4 * i:#x} " + " ".join(f"{w:#x}" for w in words[i:i + 16]))

    def read(self, address, count):
        """Any address and length."""
        first, last = address & ~3, (address + count + 3) & ~3
        n = (last - first) // 4
        return struct.pack(f"<{n}I", *self.words(first, n))[address - first:][:count]

    # --- the processor ---
    def connect(self):
        """Wakes the debug port up. If the chip does not answer, tries again while holding its reset line (PB8)."""
        try:
            text = self.line("id", log=True)
            cpu = self.word(CPUID)
        except BusPillError as e:
            if e.code != "swd":
                raise
            self.line("a PB8")
            try:
                time.sleep(0.02)
                text = self.line("id", log=True)
                self.write(DHCSR, 0xA05F0003)
                self.write(DEMCR, 0x01000001)  # stop at the first instruction
            finally:
                self.line("@ PB8")
                self.device.pins.pop("PB8", None)
            time.sleep(0.02)
            cpu = self.word(CPUID)
        self.cpu = cpu >> 4 & 0xFFF
        return text.split()[-1]

    def info(self):
        port = self.connect()
        out = {"port": port, "core": CORES.get(self.cpu, f"CPUID {self.cpu:#x}"), "name": "", "flash": None, "protected": False}
        try:
            chip = self.word(0x40015800 if self.cpu in (0xC20, 0xC60) else 0xE0042000) & 0xFFF
        except BusPillError as e:  # not an STM32
            if e.code != "swd":
                raise
            return out
        out["name"] = OTHERS.get(chip, "")
        if chip in F1 and self.cpu == 0xC23:
            out["name"], page, most = F1[chip]
            out["protected"] = bool(self.word(OBR) & 2)
            size = 0  # a protected chip does not tell it
            if not out["protected"]:
                size = self.word(0x1FFFF7E0) & 0xFFFF
                size = size if 0 < size <= most else most
            out["flash"] = {"address": FLASH, "size": size * 1024, "page": page}
        return out

    def halt_after_reset(self):
        """Resets and stops before the first instruction: clocks and watchdog are off then."""
        self.write(DHCSR, 0xA05F0003)
        self.write(DEMCR, 0x01000001)
        self.write(AIRCR, 0x05FA0004)
        end = time.monotonic() + 1
        time.sleep(0.01)
        while not self.word(DHCSR) & 1 << 17:
            if time.monotonic() > end:
                raise BusPillError("swd", "does not stop")
        self.write(DEMCR, 0x01000000)

    def run(self):
        self.write(0xE0002000, 2)  # no breakpoints: a debugger that was cut off may have left some
        self.write(DEMCR, 0)
        self.write(DHCSR, 0xA05F0000)
        self.write(AIRCR, 0x05FA0004)

    # --- STM32F1 flash ---
    def wait(self, seconds=2):
        end = time.monotonic() + seconds
        while (state := self.word(SR)) & 1:
            if time.monotonic() > end:
                raise BusPillError("swd", "flash stays busy")
        self.write(SR, 0x34)  # clears the flags
        if state & 0x14:
            raise BusPillError("flash_refused", "write protected" if state & 0x10 else "not erased")

    def unlock(self):
        self.wait()
        if self.word(CR) & LOCK:  # the keys a second time would block the flash until the next reset
            for key in KEYS:
                self.write(KEYR, key)
        if self.word(CR) & LOCK:
            raise BusPillError("flash_refused", "locked")

    def lock(self):
        self.wait()  # a busy flash ignores it
        self.write(CR, LOCK)

    def erase_page(self, address):
        self.write(CR, PER)
        self.write(AR, address)
        self.write(CR, PER | STRT)
        self.wait()

    def erase_all(self):
        self.write(CR, MER)
        self.write(CR, MER | STRT)
        self.wait(5)

    def program(self, address, data):
        self.write(CR, PG)
        for i in range(0, len(data), 64):
            part = data[i:i + 64]
            if part.strip(b"\xff"):
                self.write(address + i, *struct.unpack(f"<{len(part) // 4}I", part), half=True)
        self.wait()
        self.write(CR, 0)


def load_file(path):
    """.hex or .bin -> {address: bytes}. A .bin belongs to the start of the flash."""
    try:
        with open(path, "rb") as f:
            raw = f.read(4 << 20)
    except OSError as e:
        raise BusPillError("file_read", str(e)) from None
    if not path.lower().endswith((".hex", ".ihex")):
        if not raw or raw[:4] == b"\x7fELF":
            raise BusPillError("file_format")
        return {FLASH: raw}
    out, base, at, ended = {}, 0, None, False
    try:
        for row in raw.decode("ascii").split():
            r = bytes.fromhex(row[1:])
            if row[0] != ":" or sum(r) & 255 or len(r) != r[0] + 5:
                raise ValueError
            data = r[4:-1]
            if r[3] == 0:
                address = base + (r[1] << 8 | r[2])
                if at is None or address != at + len(out[at]):
                    at = address
                    out[at] = bytearray()
                out[at] += data
            elif r[3] in (2, 4):
                base, at = int.from_bytes(data, "big") << (4 if r[3] == 2 else 16), None
            elif r[3] == 1:
                ended = True
                break
    except (ValueError, IndexError):
        ended = False
    if not out or not ended:
        raise BusPillError("file_format")
    return {a: bytes(d) for a, d in out.items()}


def pages(parts, flash):
    """Whole pages with the data in place, the rest stays erased."""
    size, out = flash["page"], {}
    for start, data in parts.items():
        if start < flash["address"] or start + len(data) > flash["address"] + flash["size"]:
            raise BusPillError("too_big", f"{start:#010x} + {len(data)}")
        for i, b in enumerate(data):
            a = start + i
            out.setdefault(a - a % size, bytearray(b"\xff" * size))[a % size] = b
    return dict(sorted(out.items()))


def _flash(swd):
    info = swd.info()
    if not info["flash"]:
        raise BusPillError("chip_unknown", info["name"] or info["core"])
    return info


def write_file(device, path):
    parts = load_file(path)

    def work(job):
        swd = Swd(device, job)
        info = _flash(swd)
        if info["protected"]:
            raise BusPillError("protected")
        todo = pages(parts, info["flash"])
        size = info["flash"]["page"]
        job["total"] = len(todo) * size * 2
        swd.halt_after_reset()
        swd.unlock()
        try:
            for address, data in todo.items():
                swd.erase_page(address)
                swd.program(address, data)
                job["done"] += size
        finally:
            job["cancel"], stopped = False, job["cancel"]
            try:
                swd.lock()
            except BusPillError:
                pass
            job["cancel"] = stopped
        job["phase"] = "verify"
        for address, data in todo.items():
            if swd.read(address, size) != data:
                raise BusPillError("verify", f"{address:#010x}")
            job["done"] += size
        swd.run()
    device.start_job("swd_write", sum(map(len, parts.values())) * 2, work, path=path)


def read_file(device, address, count, path):
    if not (0 <= address and 0 < count <= 16 << 20 and address + count <= 1 << 32):
        raise BusPillError("range")

    def work(job):
        swd = Swd(device, job)
        swd.connect()
        with open(path, "wb") as f:
            while job["done"] < count:
                n = min(1024, count - job["done"])
                f.write(swd.read(address + job["done"], n))
                job["done"] += n
    device.start_job("swd_read", count, work, path=path)


def erase(device):
    with device._lock:
        swd = Swd(device)
        if _flash(swd)["protected"]:
            raise BusPillError("protected")
        swd.halt_after_reset()
        swd.unlock()
        swd.erase_all()
        swd.lock()


def unprotect(device):
    """Removing the read protection makes the chip erase its whole flash."""
    with device._lock:
        swd = Swd(device)
        _flash(swd)
        swd.halt_after_reset()
        swd.unlock()
        for key in KEYS:
            swd.write(OPTKEYR, key)
        swd.write(CR, OPTWRE | OPTER)
        swd.write(CR, OPTWRE | OPTER | STRT)
        swd.wait(5)
        swd.write(CR, OPTWRE | OPTPG)
        swd.write(0x1FFFF800, 0x00FF5AA5, half=True)  # not protected, other options as delivered
        swd.wait(5)
        swd.lock()
        swd.halt_after_reset()


def restart(device):
    with device._lock:
        swd = Swd(device)
        swd.connect()
        swd.run()


def file_info(path):
    parts = load_file(path)
    return {"path": path, "name": os.path.basename(path), "size": sum(map(len, parts.values())), "address": min(parts)}

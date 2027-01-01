"""Memory chips: SPI flash (25xx) and I2C EEPROMs (24Cxx). Reads, writes and erases them in the background.
Writing leaves everything alone that already has the right content, and reads back what it wrote."""
import os
import time

from device import BusPillError

EEPROMS = {"24c01": (128, 8, 1), "24c02": (256, 8, 1), "24c04": (512, 16, 1), "24c08": (1024, 16, 1), "24c16": (2048, 16, 1), "24c32": (4096, 32, 2),
           "24c64": (8192, 32, 2), "24c128": (16384, 64, 2), "24c256": (32768, 64, 2), "24c512": (65536, 128, 2)}  # size, page, address bytes


def check(at, got, wanted):
    for i, (a, b) in enumerate(zip(got, wanted)):
        if a != b:
            raise BusPillError("mem_verify", f"0x{at + i:X}")


class Flash:
    SECTOR, LINE = 4096, 64  # smallest part that can be erased; bytes per command

    def __init__(self, device, job=None):
        device.needs(2, 4)
        self.device, self.job = device, bool(job)
        device.ensure("SPI", job=self.job)
        kb = device.checked("flash", job=self.job).rpartition("  ")[2]
        self.size = min(int(kb[:-3]) * 1024, 1 << 24) if kb.endswith(" KB") else 1 << 24
        self.block = self.SECTOR

    def bus(self, *data, read=0):
        tokens = ["["] + [f"0x{b:02X}" for b in data] + ([f"r:{read}"] if read else []) + ["]"]
        return self.device.transaction(tokens, log=False, job=self.job)[0]

    def read(self, at, count): return self.device.spi_read(at, count, job=True) if self.job else self.device.spi_read(at, count)

    def prepare(self):
        if self.bus(5, read=1)[0] & 0x1C:  # the block protection bits
            raise BusPillError("mem_locked")

    def erase(self, command, at):
        self.bus(6)
        self.bus(command, at >> 16, at >> 8 & 255, at & 255)
        end = time.monotonic() + 10
        while self.bus(5, read=1)[0] & 1:
            if time.monotonic() > end:
                raise BusPillError("device", "error: flash stays busy")

    def update(self, at, data):
        """Within one sector; the rest of the sector keeps its content."""
        start = at & -self.SECTOR
        old = self.read(start, self.SECTOR)
        new = old[:at - start] + data + old[at - start + len(data):]
        if new == old:
            return
        if any(n & ~o for n, o in zip(new, old)):  # writing only turns ones into zeros
            self.erase(0x20, start)
            old = b"\xff" * self.SECTOR
        for i in range(0, self.SECTOR, self.LINE):
            if new[i:i + self.LINE] != old[i:i + self.LINE]:
                self.device.checked(f"prog {start + i:#x} {new[i:i + self.LINE].hex()}", log=False, job=True)
        check(start, self.read(start, self.SECTOR), new)


class Eeprom:
    def __init__(self, device, address, kind, job=None):
        self.device, self.job = device, bool(job)
        self.size, page, self.width = EEPROMS[kind]
        self.line, self.block = min(page, 32), min(self.size, 256)
        banks = max(1, self.size >> 8 * self.width)  # the small ones use several I2C addresses
        self.address = address & -banks
        device.ensure("I2C", job=self.job)

    def bus(self, at, data=(), read=0):
        address = self.address + (at >> 8 * self.width)
        tokens = ["[", f"0x{address << 1:02X}"] + [f"0x{b:02X}" for b in (at & (1 << 8 * self.width) - 1).to_bytes(self.width, "big") + bytes(data)]
        if read:
            tokens += ["[", f"0x{address << 1 | 1:02X}", f"r:{read}"]
        return self.device.transaction(tokens + ["]"], log=False, job=self.job)

    def read(self, at, count):
        out = b""
        while count:
            n = min(count, 256 - at % 256)
            data, acknowledged = self.bus(at, read=n)
            if not acknowledged:
                raise BusPillError("nack")
            if len(data) != n:
                raise BusPillError("incomplete")
            out, at, count = out + bytes(data), at + n, count - n
        return out

    def prepare(self): pass

    def update(self, at, data):
        old, pos = self.read(at, len(data)), 0
        while pos < len(data):
            n = min(len(data) - pos, self.line - (at + pos) % self.line)  # not over the end of a page
            part = data[pos:pos + n]
            if part != old[pos:pos + n]:
                if not self.bus(at + pos, part)[1]:
                    raise BusPillError("mem_verify", f"0x{at + pos:X}")
                end = time.monotonic() + 0.2
                while not self.bus(at + pos)[1]:  # does not answer until it is done
                    if time.monotonic() > end:
                        raise BusPillError("nack")
            pos += n
        if data != old:
            check(at, self.read(at, len(data)), data)


def file_info(path):
    try:
        return {"path": path, "name": os.path.basename(path), "size": os.path.getsize(path)}
    except OSError as e:
        raise BusPillError("file_read", str(e)) from None


def save(device, kind, chip, at, count, path):
    """chip(job) opens the chip. Progress is in device.job."""
    def work(job):
        memory = chip(job)
        if not 0 <= at < at + count <= memory.size:
            raise BusPillError("range")
        with open(path, "wb") as f:
            while job["done"] < count:
                if job["cancel"]:
                    raise BusPillError("stopped")
                n = min(4096, count - job["done"])
                f.write(memory.read(at + job["done"], n))
                job["done"] += n
    device.start_job(kind + "_read", count, work, path=path)


def write(device, kind, chip, at, path):
    try:
        with open(path, "rb") as f:
            data = f.read((1 << 24) + 1)
    except OSError as e:
        raise BusPillError("file_read", str(e)) from None
    if not data or at < 0:
        raise BusPillError("range")

    def work(job):
        job["whole"] = True  # cancelling waits for the end of a block, so that no sector stays erased
        memory = chip(job)
        if at + len(data) > memory.size:
            raise BusPillError("mem_big", f"{memory.size} Bytes")
        memory.prepare()
        while job["done"] < len(data):
            if job["cancel"]:
                raise BusPillError("stopped")
            pos = at + job["done"]
            n = min(len(data) - job["done"], memory.block - pos % memory.block)
            memory.update(pos, data[job["done"]:][:n])
            job["done"] += n
    device.start_job(kind + "_write", len(data), work)


def erase_flash(device, size):
    """Block by block: shows the progress and can be cancelled. size: from spi_flash()"""
    def work(job):
        job["whole"] = True
        memory = Flash(device, job)
        memory.prepare()
        step, command = (65536, 0xD8) if size >= 65536 else (4096, 0x20)
        for at in range(0, size, step):
            if job["cancel"]:
                raise BusPillError("stopped")
            blank = b"\xff" * step
            if memory.read(at, step) != blank:
                memory.erase(command, at)
                check(at, memory.read(at, step), blank)
            job["done"] += step
    if not 0 < size <= 1 << 24:
        raise BusPillError("range")
    device.start_job("spi_erase", size, work)

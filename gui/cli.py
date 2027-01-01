"""Commands for scripts, PlatformIO and VS Code: info, flash FILE, gdb [PORT]."""
import ctypes
import os
import sys
import time

import gdbserver
import swd
from device import BusPillError, Device

COMMANDS = ("info", "flash", "gdb")
ERRORS = {
    "searching": "no BusPill found, connect it to USB", "port_busy": "another program uses the BusPill; in the BusPill app click Disconnect",
    "old_firmware": "the BusPill needs firmware 2.3.0 or later", "needs_firmware": "the BusPill needs firmware 2.3.0 or later",
    "protected": "the chip is read protected; remove that in the BusPill app, which erases the chip",
    "chip_unknown": "cannot write this chip yet", "too_big": "the firmware does not fit into the flash", "verify": "verifying failed, check the wires",
    "file_format": "not a valid .bin or .hex file", "file_read": "cannot read the file", "not_connected": "the BusPill was unplugged",
    "timeout": "the BusPill does not answer, plug it in again", "swd": "the chip says", "flash_refused": "the flash cannot be written"}


def parent_watch():
    """The exe runs as two processes. Whoever stops it, such as PlatformIO, only stops the first one."""
    if not getattr(sys, "frozen", False):
        return lambda: True
    kernel = ctypes.windll.kernel32
    kernel.OpenProcess.restype = ctypes.c_void_p
    parent = ctypes.c_void_p(kernel.OpenProcess(0x100000, False, os.getppid()))  # may wait for its end
    return lambda: kernel.WaitForSingleObject(parent, 0) == 0x102  # still running


def connect(device, seconds=6):
    end = time.monotonic() + seconds
    while device.status != "connected":
        if time.monotonic() > end or device.status == "old_firmware":
            raise BusPillError(device.status)
        time.sleep(0.05)


def flash(device, path):
    swd.write_file(device, path)
    while device.job or not device.job_result:
        time.sleep(0.02)
    result = device.job_result
    if "error" in result:
        raise BusPillError(result["error"], result["detail"])
    return result["done"] // 2


def main(args, device=None):
    for stream in (sys.stdout, sys.stderr):  # None: the exe was started without a console or pipe
        if stream:
            stream.reconfigure(line_buffering=True, errors="replace")
    command, rest = args[0], args[1:]
    if len(rest) != {"info": 0, "flash": 1}.get(command, len(rest[:1])) or command == "gdb" and rest and not rest[0].isdigit():
        print("usage: info | flash FILE.bin/.hex | gdb [PORT]", file=sys.stderr)
        return 2
    device = device or Device()
    try:
        connect(device)
        if command == "info":
            info = swd.Swd(device).info()
            print(info["name"] or "unknown chip", info["core"], f"{info['flash']['size'] // 1024} KB flash" if info["flash"] and info["flash"]["size"] else "",
                  "read protected" if info["protected"] else "")
        elif command == "flash":
            start = time.monotonic()
            print(f"{flash(device, rest[0]) / 1024:.0f} KB written and verified in {time.monotonic() - start:.1f} s, the chip is running")
        else:
            gdbserver.serve(device, int(rest[0]) if rest else 3333, wanted=parent_watch())
    except BusPillError as e:
        detail = {"no target": "no answer; check GND, SWCLK, SWDIO and the supply"}.get(e.detail, e.detail)
        print("error: " + ERRORS.get(e.code, e.code) + (f" ({detail})" if detail else ""), file=sys.stderr)
        return 1
    except OSError as e:
        print(f"error: {e}", file=sys.stderr)
        return 1
    finally:
        device.close()
    return 0

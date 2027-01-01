"""Modbus RTU master: builds requests, checks answers."""
import struct

from device import BusPillError


def crc(data):
    c = 0xFFFF
    for b in data:
        c ^= b
        for _ in range(8):
            c = c >> 1 ^ (0xA001 if c & 1 else 0)
    return struct.pack("<H", c)


def request(unit, function, address, data):
    """data: how many to read (functions 1 to 4) or the list of values to write (5 = coils, 6 = registers)."""
    count = data if function <= 4 else len(data)
    most = {1: 2000, 2: 2000, 3: 125, 4: 125, 5: 1968, 6: 123}[function]
    if not (1 <= unit <= 247 and 0 <= address and 1 <= count <= most and address + count <= 65536):
        raise BusPillError("range")
    if function <= 4:
        body = struct.pack(">BHH", function, address, count)
    elif function == 5:
        if any(v not in (0, 1) for v in data):
            raise BusPillError("range")
        if count == 1:
            body = struct.pack(">BHH", 5, address, data[0] * 0xFF00)
        else:
            bits = sum(v << i for i, v in enumerate(data)).to_bytes((count + 7) // 8, "little")
            body = struct.pack(">BHHB", 15, address, count, len(bits)) + bits
    else:
        if any(not -32768 <= v <= 65535 for v in data):
            raise BusPillError("range")
        words = struct.pack(f">{count}H", *(v & 0xFFFF for v in data))
        body = struct.pack(">BH", 6, address) + words if count == 1 else struct.pack(">BHHB", 16, address, count, 2 * count) + words
    frame = bytes([unit]) + body
    return frame + crc(frame)


def without_echo(sent, got):
    """Some RS485 adapters also receive what they send. The answer to 5 and 6 looks the same as the request."""
    if got.startswith(sent) and (len(got) > len(sent) or sent[1] not in (5, 6)):
        return got[len(sent):]
    return got


def complete(sent, got):
    if sent[1] not in (5, 6) and sent.startswith(got):  # nothing yet, or an echo still coming in
        return False
    got = without_echo(sent, got)
    if len(got) < 5:
        return False
    return len(got) >= (5 if got[1] & 0x80 else got[2] + 5 if got[1] <= 4 else 8)


def answer(sent, got):
    """The values read, or [] after writing."""
    whole = complete(sent, got)
    got = without_echo(sent, got)
    if not got:
        raise BusPillError("mb_silent")
    if not whole or crc(got[:-2]) != got[-2:]:
        raise BusPillError("mb_garbled")
    if got[0] != sent[0] or got[1] & 0x7F != sent[1]:
        raise BusPillError("mb_other")
    if got[1] & 0x80:
        raise BusPillError("mb_refused", str(got[2]))
    if got[1] > 4:
        return []
    count, data = struct.unpack(">H", sent[4:6])[0], got[3:-2]
    if len(data) != ((count + 7) // 8 if got[1] <= 2 else 2 * count):
        raise BusPillError("mb_garbled")
    if got[1] <= 2:
        return [data[i // 8] >> i % 8 & 1 for i in range(count)]
    return list(struct.unpack(f">{count}H", data))


def transact(device, unit, function, address, data, timeout=0.6):
    sent = request(unit, function, address, data)
    return answer(sent, device.exchange(sent, lambda got: complete(sent, got), timeout))

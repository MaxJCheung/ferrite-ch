#!/usr/bin/env python3
"""Read the whole SPI flash from Ferrite's `reader`, into a raw backup file.

Usage:
    pip3 install pyserial
    python3 rt950-dump.py /dev/cu.usbserial-1130 backup.bin
"""
import sys
import time
import struct
import zlib
import re

import serial

ACK = b"\x06"
NAK = b"\x15"
CAN = b"\x18"
HDR = 10
SYNC = b"FDS1"
SYNC_OK = b"FDOK"
CONSOLE_BAUD = 115200
# Use the console rate for the whole dump: no UART reclock after `ready`, so
# a flaky CH340 cable is far less likely to drift out of sync mid-transfer.
FAST_BAUD = 115200

TYPE_BLOCK = ord("B")
TYPE_END = ord("E")


def read_until(ser, needle=b"> ", max_t=4.0):
    buf = bytearray()
    t0 = time.time()
    while time.time() - t0 < max_t:
        b = ser.read(1)
        if b:
            buf += b
            if buf.endswith(needle):
                break
        else:
            time.sleep(0.005)
    return buf


def read_exact(ser, n, max_t=10.0):
    out = bytearray()
    t0 = time.time()
    while len(out) < n and time.time() - t0 < max_t:
        chunk = ser.read(n - len(out))
        if chunk:
            out += chunk
        else:
            time.sleep(0.001)
    if len(out) != n:
        raise IOError(f"short read: wanted {n}, got {len(out)}")
    return bytes(out)


def parse_size(text):
    m = re.search(r"(\d+)\s*MB", text) or re.search(r"(\d+)\s*KB", text)
    if not m:
        return None
    n = int(m.group(1))
    if "MB" in m.group(0).upper():
        return n * 1024 * 1024
    return n * 1024


def main():
    port = sys.argv[1]
    out = sys.argv[2]
    ser = serial.Serial(port, CONSOLE_BAUD, timeout=1)
    time.sleep(0.5)
    ser.reset_input_buffer()

    ser.write(b"flash\n")
    flash_line = read_until(ser, b"> ", 5).decode("ascii", "replace")
    print("[reader]", flash_line.replace("\r\n", " ").strip())
    size = parse_size(flash_line)
    if size is None:
        size = 4 * 1024 * 1024
        print(f"[!] could not parse chip size, assuming 4 MB ({size} bytes)")
    else:
        print(f"[+] chip size {size} bytes ({size // 1024 // 1024} MB)")

    ser.write(f"fdump 0 {size} {FAST_BAUD}\n".encode())
    ready = read_until(ser, b"ready", 5).decode("ascii", "replace")
    print("[reader]", ready.replace("\r\n", " ").strip())
    if "ready" not in ready:
        print("[!] reader did not answer 'ready'")
        return 1

    # Reader switches baud as soon as it has printed "ready"; switch immediately,
    # then bind the binary handshake to the fast rate.
    ser.baudrate = FAST_BAUD
    time.sleep(0.05)
    ser.reset_input_buffer()

    ok = False
    for _ in range(30):
        ser.write(SYNC)
        ser.flush()
        buf = b""
        t0 = time.time()
        while time.time() - t0 < 0.6:
            b = ser.read(1)
            if not b:
                time.sleep(0.002)
                continue
            buf += b
            if buf.endswith(SYNC_OK):
                ok = True
                break
        if ok:
            break
    if not ok:
        print("[!] no FDOK handshake")
        return 1
    print("[+] handshake ok, receiving blocks...")

    data = bytearray()
    data_crc = None
    blocks = 0
    while True:
        hdr = read_exact(ser, HDR, 10)
        if hdr[:2] != b"FD":
            print("[!] lost frame sync")
            return 1
        typ = hdr[2]
        addr = struct.unpack("<I", hdr[4:8])[0]
        ln = struct.unpack("<H", hdr[8:10])[0]
        payload = read_exact(ser, ln + 4, 10)
        body = payload[:ln]
        crc = struct.unpack("<I", payload[ln:ln + 4])[0]
        expect = zlib.crc32(body, zlib.crc32(hdr)) & 0xFFFFFFFF
        if crc != expect:
            ser.write(NAK)
            continue
        ser.write(ACK)
        if typ == TYPE_BLOCK:
            data += body
            blocks += 1
            if blocks % 64 == 0:
                print(f"    {len(data)} / {size}")
        elif typ == TYPE_END:
            _, elen, data_crc, resends = struct.unpack("<IIII", body)
            print(f"[+] done: {elen} bytes, {blocks} blocks, {resends} resends")
            break
        else:
            print(f"[!] unknown frame type {typ!r}")
            ser.write(CAN)
            return 1

    ser.baudrate = CONSOLE_BAUD
    time.sleep(0.7)
    tail = read_until(ser, b"> ", 3).decode("ascii", "replace")
    print("[reader]", tail.replace("\r\n", " ").strip())

    actual = zlib.crc32(bytes(data)) & 0xFFFFFFFF
    if data_crc is not None and actual != data_crc:
        print(f"[!] DATA CRC MISMATCH: got {actual:08X}, reader {data_crc:08X}")
        return 1
    with open(out, "wb") as f:
        f.write(bytes(data))
    print(f"[+] backed up {len(data)} bytes to {out}, crc32 {actual:08X}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
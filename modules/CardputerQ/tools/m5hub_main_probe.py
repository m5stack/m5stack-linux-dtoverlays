#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
#
# SPDX-License-Identifier: MIT
"""Probe the CardputerZeroQ hub MCU over raw spidev using the mainline
(.slave/cardputerq main) SPI protocol, or the IAP bootloader protocol.

Mainline frame: u16 LE header + payload + u16 LE CRC-16/CCITT-FALSE.
  TOKEN header bits: 0 TYPE=0 | 1 P | 3:2 TID | 7:4 FUNC | 11:8 LEN | 15:12 ARG
  FUNC0/ARG1 HELLO   -> 15 B: ver, features, reserved, UID[12]
  FUNC0/ARG2 HEARTBEAT (2 B seq) -> echo
  FUNC0/ARG5 DATA_STATUS -> 15 B snapshot
MISO idles at 0xFF; HOST_READY (TLMM gpio28) is active low.

Needs no python modules beyond the standard library.
"""
import argparse
import ctypes
import fcntl
import os
import subprocess
import sys
import time

SPI_IOC_WR_MODE = 0x40016B01
SPI_IOC_WR_BITS_PER_WORD = 0x40016B03
SPI_IOC_WR_MAX_SPEED_HZ = 0x40046B04
SPI_IOC_MESSAGE_1 = 0x40206B00
DUMMY = 0xFF


class SpiIocTransfer(ctypes.Structure):
    _fields_ = [
        ("tx_buf", ctypes.c_uint64),
        ("rx_buf", ctypes.c_uint64),
        ("len", ctypes.c_uint32),
        ("speed_hz", ctypes.c_uint32),
        ("delay_usecs", ctypes.c_uint16),
        ("bits_per_word", ctypes.c_uint8),
        ("cs_change", ctypes.c_uint8),
        ("tx_nbits", ctypes.c_uint8),
        ("rx_nbits", ctypes.c_uint8),
        ("word_delay_usecs", ctypes.c_uint8),
        ("pad", ctypes.c_uint8),
    ]


class Spi:
    def __init__(self, path, speed, mode):
        self.fd = os.open(path, os.O_RDWR)
        self.speed = speed
        fcntl.ioctl(self.fd, SPI_IOC_WR_MODE, bytes([mode]))
        fcntl.ioctl(self.fd, SPI_IOC_WR_BITS_PER_WORD, bytes([8]))
        fcntl.ioctl(self.fd, SPI_IOC_WR_MAX_SPEED_HZ, speed.to_bytes(4, "little"))

    def xfer(self, tx):
        """One CS-low transaction; returns the MISO bytes."""
        n = len(tx)
        txb = ctypes.create_string_buffer(bytes(tx), n)
        rxb = ctypes.create_string_buffer(n)
        t = SpiIocTransfer(tx_buf=ctypes.addressof(txb), rx_buf=ctypes.addressof(rxb),
                           len=n, speed_hz=self.speed, bits_per_word=8)
        fcntl.ioctl(self.fd, SPI_IOC_MESSAGE_1, t)
        return rxb.raw[:n]


class HostReady:
    """HOST_READY via libgpiod v2 CLI; None if unavailable/busy."""

    def __init__(self, chip, line):
        self.chip, self.line = chip, str(line)

    def get(self):
        try:
            out = subprocess.run(["gpioget", "--numeric", "-c", self.chip, self.line],
                                 capture_output=True, text=True, timeout=2)
        except (OSError, subprocess.TimeoutExpired):
            return None
        if out.returncode != 0:
            return None
        return int(out.stdout.strip())

    def wait_low(self, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            v = self.get()
            if v is None or v == 0:
                return v
            time.sleep(0.002)
        return 1


def crc16_ccitt_false(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def build_token(tid, func, arg, payload=b""):
    assert len(payload) <= 15
    hdr = 0 | (1 << 1) | ((tid & 3) << 2) | ((func & 0xF) << 4) | (len(payload) << 8) | ((arg & 0xF) << 12)
    body = hdr.to_bytes(2, "little") + bytes(payload)
    return body + crc16_ccitt_false(body).to_bytes(2, "little")


def frame_len(hdr):
    plen = (hdr >> 8) & 0xF if (hdr & 1) == 0 else hdr >> 8
    return 2 + plen + 2


def scan_frames(buf):
    """Find CRC-valid mainline frames in a MISO byte stream."""
    found, i = [], 0
    while i + 4 <= len(buf):
        if buf[i] == DUMMY:
            i += 1
            continue
        hdr = buf[i] | (buf[i + 1] << 8)
        n = frame_len(hdr)
        if i + n <= len(buf):
            body, crc = buf[i:i + n - 2], buf[i + n - 2] | (buf[i + n - 1] << 8)
            if crc16_ccitt_false(body) == crc:
                found.append((i, hdr, bytes(buf[i + 2:i + n - 2])))
                i += n
                continue
        i += 1
    return found


def describe(hdr, payload):
    if hdr & 1:
        return "DATA pid=%d ch=%d len=%d payload=%s" % (
            (hdr >> 1) & 3, (hdr >> 3) & 0x1F, hdr >> 8, payload.hex(" "))
    s = "TOKEN p=%d tid=%d func=%d len=%d arg=%d payload=%s" % (
        (hdr >> 1) & 1, (hdr >> 2) & 3, (hdr >> 4) & 0xF, (hdr >> 8) & 0xF, hdr >> 12, payload.hex(" "))
    if (hdr >> 4) & 0xF == 0 and hdr >> 12 == 1 and len(payload) == 15:
        s += "\n    HELLO: fw_version=%d features=0x%02x reserved=%d uid=%s" % (
            payload[0], payload[1], payload[2], payload[3:].hex())
    return s


def hexs(b):
    return b.hex(" ")


def request(spi, hr, frame, read_len, attempts, wait):
    print("  MOSI  (%2d B): %s" % (len(frame), hexs(frame)))
    rx = spi.xfer(frame)
    print("  MISO@cmd     : %s" % hexs(rx))
    stream = bytearray(rx)
    for n in range(attempts):
        lvl = hr.wait_low(wait) if hr else None
        rx = spi.xfer(bytes([DUMMY]) * read_len)
        stream += rx
        nonff = sum(1 for b in rx if b != DUMMY)
        print("  read#%d HOST_READY=%s nonFF=%d: %s" % (
            n, "?" if lvl is None else lvl, nonff, hexs(rx)))
        frames = scan_frames(rx)
        if frames:
            for off, hdr, pl in frames:
                print("  -> frame@%d %s" % (off, describe(hdr, pl)))
            return frames
        time.sleep(0.01)
    frames = scan_frames(stream)
    for off, hdr, pl in frames:
        print("  -> (stream) frame@%d %s" % (off, describe(hdr, pl)))
    if not frames:
        print("  -> no CRC-valid mainline frame")
    return frames


def iap_read(spi, hr, wait):
    lvl = hr.wait_low(wait) if hr else None
    rx = spi.xfer(bytes([0x03]) + bytes([DUMMY]) * 7)
    print("  IAP OPC_READ HOST_READY=%s MISO: %s" % ("?" if lvl is None else lvl, hexs(rx)))
    if rx[0] != DUMMY or rx[1] != DUMMY:
        print("    opcode=0x%02x status=0x%02x addr=0x%08x len=%d" % (
            rx[0], rx[1], int.from_bytes(rx[2:6], "big"), int.from_bytes(rx[6:8], "big")))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-d", "--device", default="/dev/spidev0.0")
    ap.add_argument("-s", "--speed", type=int, default=1_000_000, help="SCLK Hz (default 1 MHz)")
    ap.add_argument("-m", "--mode", type=int, default=0)
    ap.add_argument("--chip", default="gpiochip1", help="TLMM gpiochip for HOST_READY")
    ap.add_argument("--ready-line", type=int, default=28)
    ap.add_argument("--no-ready", action="store_true", help="do not sample HOST_READY")
    ap.add_argument("--read-len", type=int, default=48)
    ap.add_argument("--attempts", type=int, default=5)
    ap.add_argument("--wait", type=float, default=0.2, help="HOST_READY low wait per read (s)")
    ap.add_argument("--raw", type=int, default=32, help="idle 0xFF clock-out length first (0=skip)")
    ap.add_argument("--iap", action="store_true", help="also try IAP OPC_READ (0x03)")
    args = ap.parse_args()

    spi = Spi(args.device, args.speed, args.mode)
    hr = None if args.no_ready else HostReady(args.chip, args.ready_line)
    print("device=%s speed=%d mode=%d" % (args.device, args.speed, args.mode))
    if hr:
        print("HOST_READY (%s line %d) idle level = %s" % (args.chip, args.ready_line, hr.get()))

    if args.raw:
        print("[raw] %d B of 0xFF:" % args.raw)
        rx = spi.xfer(bytes([DUMMY]) * args.raw)
        print("  MISO: %s" % hexs(rx))
        for off, hdr, pl in scan_frames(rx):
            print("  -> stale frame@%d %s" % (off, describe(hdr, pl)))

    ok = 0
    print("[HELLO] FUNC0 ARG1 tid=1")
    ok += bool(request(spi, hr, build_token(1, 0, 1), args.read_len, args.attempts, args.wait))
    print("[HEARTBEAT] FUNC0 ARG2 tid=2 seq=0x5aa5")
    ok += bool(request(spi, hr, build_token(2, 0, 2, b"\xa5\x5a"), args.read_len, args.attempts, args.wait))
    print("[DATA_STATUS] FUNC0 ARG5 tid=3")
    ok += bool(request(spi, hr, build_token(3, 0, 5), args.read_len, args.attempts, args.wait))
    if args.iap:
        print("[IAP] bootloader status read")
        iap_read(spi, hr, args.wait)
    if hr:
        print("HOST_READY final level = %s" % hr.get())
    print("result: %d/3 mainline requests answered" % ok)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

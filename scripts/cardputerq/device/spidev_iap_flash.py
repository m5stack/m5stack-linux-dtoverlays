#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
#
# SPDX-License-Identifier: MIT
"""CardputerZeroQ MCU firmware update over a raw spidev link (IAP bootloader).

Covers the "old factory firmware -> current firmware" path of the
CardputerZeroQ bring-up SOP.  It speaks only the resident IAP bootloader
protocol (CardputerQ-IAP, IAP_UPGRADE_PROTOCOL.md); it never depends on the
running APP protocol generation.

Flow
  1. (optional) ask a responsive APP to reset itself into the IAP window by
     sending the legacy MCU_RESET token in both old wire generations;
  2. otherwise wait for an external MCU reset (short TP11 to GND, or power
     cycle) and poll OPC_IAP (0x5A) until the bootloader answers 5A/OK;
  3. write the 55 x 2 KiB APP pages (OPC_WREN, erase+program+verify per page);
  4. OPC_USRCD (0x77) validates the image CRC and jumps to the APP;
  5. optionally read SYS_VERSION with the rev26 TOKEN framing to prove that
     the freshly written firmware is alive.

Writes nothing before the bootloader acknowledged OPC_IAP.

Requires root (spidev is root-only) and libgpiod v2 tools (`gpioget`).
"""
from __future__ import annotations

import argparse
import ctypes
import fcntl
import os
import struct
import subprocess
import sys
import time
import zlib

SPI_IOC_WR_MODE = 0x40016B01
SPI_IOC_WR_BITS = 0x40016B03
SPI_IOC_WR_SPEED = 0x40046B04
SPI_IOC_MESSAGE_1 = 0x40206B00

APP_ADDR = 0x08002800
PAGE = 0x800
APP_SIZE = 112640  # 0x1B800 = 55 pages, CRC32 in the last 4 bytes

ST = {0: "OK", 1: "NOT_ENTERED", 2: "BAD_COMMAND", 3: "BAD_LENGTH",
      4: "BAD_ADDRESS", 5: "ERASE_ERR", 6: "PROGRAM_ERR", 7: "VERIFY_ERR",
      8: "APP_INVALID", 9: "TRANSPORT_ERR"}

OPC_READ, OPC_WREN, OPC_IAP, OPC_USRCD = 0x03, 0x06, 0x5A, 0x77

# rev26 TOKEN framing (FUNC[7:3] | TID[2:1] | TYPE=0, byte1 = LEN, CRC-8/ATM)
FUNC_SYS = 8
SYS_SUB_VERSION = 1


class Xfer(ctypes.Structure):
    _fields_ = [("tx", ctypes.c_uint64), ("rx", ctypes.c_uint64),
                ("len", ctypes.c_uint32), ("speed", ctypes.c_uint32),
                ("delay", ctypes.c_uint16), ("bpw", ctypes.c_uint8),
                ("cs_change", ctypes.c_uint8), ("txn", ctypes.c_uint8),
                ("rxn", ctypes.c_uint8), ("wdelay", ctypes.c_uint8),
                ("pad", ctypes.c_uint8)]


class Spi:
    def __init__(self, path: str, speed: int) -> None:
        self.fd = os.open(path, os.O_RDWR)
        self.speed = speed
        fcntl.ioctl(self.fd, SPI_IOC_WR_MODE, bytes([0]))
        fcntl.ioctl(self.fd, SPI_IOC_WR_BITS, bytes([8]))
        fcntl.ioctl(self.fd, SPI_IOC_WR_SPEED, speed.to_bytes(4, "little"))

    def xfer(self, tx: bytes) -> bytes:
        n = len(tx)
        tb = ctypes.create_string_buffer(bytes(tx), n)
        rb = ctypes.create_string_buffer(n)
        t = Xfer(tx=ctypes.addressof(tb), rx=ctypes.addressof(rb), len=n,
                 speed=self.speed, bpw=8)
        fcntl.ioctl(self.fd, SPI_IOC_MESSAGE_1, t)
        return rb.raw[:n]

    def close(self) -> None:
        os.close(self.fd)


def host_ready(chip: str, line: int):
    try:
        out = subprocess.run(["gpioget", "--numeric", "-c", chip, str(line)],
                             capture_output=True, text=True, timeout=2)
    except (OSError, subprocess.TimeoutExpired):
        return None
    if out.returncode != 0:
        return None
    return int(out.stdout.strip())


def wait_hr_low(chip: str, line: int, timeout: float) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if host_ready(chip, line) == 0:
            return True
        time.sleep(0.002)
    return False


def read_resp(spi: Spi):
    r = spi.xfer(bytes([OPC_READ]) + b"\xff" * 7)
    return r[0], r[1], int.from_bytes(r[2:6], "big"), int.from_bytes(r[6:8], "big"), r


def iap_cmd(spi, tx, op, timeout, chip, line, tag):
    spi.xfer(tx)
    if not wait_hr_low(chip, line, timeout):
        raise TimeoutError(f"{tag}: HOST_READY never went low")
    o, s, a, l, raw = read_resp(spi)
    if o != op or s != 0:
        raise RuntimeError(f"{tag}: bad response op=0x{o:02x} status={ST.get(s, hex(s))} "
                           f"addr=0x{a:08x} len={l} raw={raw.hex(' ')}")
    return a, l


def crc8_atm(data: bytes) -> int:
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c


def crc16_ccitt_false(data: bytes) -> int:
    c = 0xFFFF
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
    return c


def legacy_token(func: int, arg: int, tid: int = 0, payload: bytes = b"") -> bytes:
    """Old (v1 / v2-old) TOKEN framing: [P|TID|FUNC][LEN|ARG][payload] + CRC."""
    body = bytes([(1 << 1) | ((tid & 3) << 2) | ((func & 0xF) << 4),
                  ((arg & 0xF) << 4) | (len(payload) & 0xF)]) + bytes(payload)
    return body


def rev26_token(tid: int, func: int, payload: bytes = b"") -> bytes:
    body = bytes([(func << 3) | ((tid & 3) << 1), len(payload) & 0xFF]) + bytes(payload)
    return body + bytes([crc8_atm(body)])


def try_app_reset(spi: Spi, chip: str, line: int, wait_s: float) -> bool:
    """Ask the running APP to reset into the IAP window (both old generations)."""
    for name, frame in (
        ("v1/CRC-16", legacy_token(0, 3) + struct.pack("<H", crc16_ccitt_false(legacy_token(0, 3)))),
        ("v2-old/CRC-8", legacy_token(0, 3) + bytes([crc8_atm(legacy_token(0, 3))])),
    ):
        print(f"  APP reset attempt ({name}): {frame.hex(' ')}", flush=True)
        spi.xfer(frame)
        time.sleep(0.005)
        # clock the acknowledgement out so the APP can act on the reset
        for _ in range(4):
            spi.xfer(b"\xff" * 16)
            time.sleep(0.002)
        end = time.monotonic() + wait_s
        while time.monotonic() < end:
            spi.xfer(bytes([OPC_IAP]))
            if host_ready(chip, line) == 0:
                o, s, a, l, raw = read_resp(spi)
                if o == OPC_IAP and s == 0:
                    print(f"  IAP entered after APP reset ({name})", flush=True)
                    return True
                print(f"  unexpected reply {raw.hex(' ')}", flush=True)
            time.sleep(0.002)
    return False


def wait_for_iap(spi: Spi, chip: str, line: int, wait_s: float, manual: bool) -> bool:
    what = "external MCU reset (short TP11 to GND)" if manual else "APP reset"
    print(f"Waiting up to {wait_s:.0f}s for the IAP window; {what} ...", flush=True)
    t0 = time.monotonic()
    last = t0
    n = 0
    while time.monotonic() - t0 < wait_s:
        spi.xfer(bytes([OPC_IAP]))
        n += 1
        if host_ready(chip, line) == 0:
            o, s, a, l, raw = read_resp(spi)
            print(f"  response after {n} pokes ({(time.monotonic()-t0)*1000:.0f} ms): "
                  f"op=0x{o:02x} status={ST.get(s, hex(s))} raw={raw.hex(' ')}", flush=True)
            if o == OPC_IAP and s == 0:
                return True
        if time.monotonic() - last >= 10:
            print(f"  ... {time.monotonic()-t0:.0f}s elapsed, {n} pokes", flush=True)
            last = time.monotonic()
        time.sleep(0.002)
    return False


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("image")
    ap.add_argument("--device", default="/dev/spidev0.0")
    ap.add_argument("--speed", type=int, default=1_000_000)
    ap.add_argument("--chip", default="gpiochip1", help="TLMM gpiochip")
    ap.add_argument("--ready-line", type=int, default=28, help="HOST_READY GPIO")
    ap.add_argument("--wait", type=float, default=300.0,
                    help="seconds to wait for an external MCU reset")
    ap.add_argument("--try-app-reset", action="store_true",
                    help="first ask a responsive APP to reset into IAP")
    ap.add_argument("--enter-only", action="store_true")
    ap.add_argument("--verify-sysversion", action="store_true",
                    help="after the jump, read SYS_VERSION with rev26 framing")
    a = ap.parse_args()

    img = open(a.image, "rb").read()
    if len(img) != APP_SIZE:
        sys.exit(f"image must be {APP_SIZE} bytes, got {len(img)}")
    crc = struct.unpack("<I", img[-4:])[0]
    if zlib.crc32(img[:-4]) & 0xFFFFFFFF != crc:
        sys.exit("image CRC32 field mismatch")
    print(f"image ok: {len(img)} B, CRC32=0x{crc:08X}", flush=True)

    spi = Spi(a.device, a.speed)
    print(f"device={a.device} speed={a.speed} HOST_READY={a.chip}:{a.ready_line} "
          f"idle={host_ready(a.chip, a.ready_line)}", flush=True)

    entered = False
    if a.try_app_reset:
        entered = try_app_reset(spi, a.chip, a.ready_line, 3.0)
    if not entered:
        entered = wait_for_iap(spi, a.chip, a.ready_line, a.wait,
                               manual=not a.try_app_reset)
    if not entered:
        sys.exit("IAP entry not acknowledged; nothing written")
    print("IAP entered (5A/OK)", flush=True)
    if a.enter_only:
        spi.close()
        return 0

    pages = APP_SIZE // PAGE
    t0 = time.monotonic()
    for i in range(pages):
        addr = APP_ADDR + i * PAGE
        data = img[i * PAGE:(i + 1) * PAGE]
        hdr = bytes([OPC_WREN]) + addr.to_bytes(4, "big") + PAGE.to_bytes(2, "big") + b"\x00"
        ra, rl = iap_cmd(spi, hdr + data, OPC_WREN, 3.0, a.chip, a.ready_line,
                         f"WREN page {i}")
        if ra != addr or rl != PAGE:
            sys.exit(f"page {i}: echoed addr/len mismatch 0x{ra:08x}/{rl}")
        time.sleep(0.02)  # let the bootloader re-arm its DMA
        if i % 5 == 0 or i == pages - 1:
            print(f"  page {i + 1:2d}/{pages} @0x{addr:08x} OK", flush=True)
    print(f"all pages written in {time.monotonic() - t0:.1f}s", flush=True)

    iap_cmd(spi, bytes([OPC_USRCD]), OPC_USRCD, 3.0, a.chip, a.ready_line, "USRCD")
    print("USRCD OK: APP CRC verified", flush=True)
    time.sleep(0.05)
    spi.xfer(bytes([OPC_READ]) + b"\xff" * 7)  # this OPC_READ performs the jump
    time.sleep(0.1)
    print("jump to APP triggered", flush=True)

    if a.verify_sysversion:
        time.sleep(0.2)
        ok = False
        for attempt in range(20):
            frame = rev26_token(1, FUNC_SYS, bytes([SYS_SUB_VERSION]))
            spi.xfer(frame)
            end = time.monotonic() + 0.1
            while time.monotonic() < end:
                if host_ready(a.chip, a.ready_line) == 0:
                    rx = spi.xfer(b"\xff" * 64)
                    body = bytes([(FUNC_SYS << 3) | (1 << 1), 16]) + rx
                    # scan for a CRC-valid TOKEN response carrying LEN=16
                    for off in range(len(rx) - 3):
                        hdr = rx[off:off + 2]
                        if hdr[0] & 1:
                            continue
                        ln = hdr[1]
                        if ln != 16 or off + 2 + ln + 1 > len(rx):
                            continue
                        frame_bytes = rx[off:off + 2 + ln + 1]
                        if crc8_atm(frame_bytes[:-1]) == frame_bytes[-1]:
                            pay = frame_bytes[2:-1]
                            print(f"  SYS_VERSION: status={pay[0]} fw=0x{pay[1]:02X} "
                                  f"features=0x{pay[2]:02X}", flush=True)
                            ok = True
                            break
                    if ok:
                        break
                time.sleep(0.02)
            if ok:
                break
        if not ok:
            print("  SYS_VERSION verify: no valid answer (firmware may still boot later)",
                  flush=True)
    spi.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

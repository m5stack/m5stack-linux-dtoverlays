#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
#
# SPDX-License-Identifier: MIT
"""Userspace CLI for /dev/m5io-hubdev (m5io-hub-core.ko).

Uses only the standard library: ioctl numbers and structure layouts are
computed here from ``m5io-hub-uapi.h`` (ABI version 1), no C header is needed.

The device admits one opener at a time.  UART3 state (CONFIG, RX buffer)
belongs to that open file: when the process exits the driver unregisters the
RX callback and RESETs UART3.  Each ``uart3`` subcommand below opens the
device itself, so ``uart3 config`` followed by a separate ``uart3 send`` would
lose the configuration in between.  Use the combined forms instead::

    m5io_hubdev.py info
    m5io_hubdev.py funmode 17 gpio
    m5io_hubdev.py uart3 --baud 115200 send 48656c6c6f
    m5io_hubdev.py uart3 --baud 115200 recv --timeout 0.5 --max 256
    m5io_hubdev.py uart3 --baud 115200 loop 55aa --timeout 1
    m5io_hubdev.py uart3 status
    m5io_hubdev.py uart3 reset

``--baud`` (with ``--dbit/--parity/--sbit``) issues UART3_CONFIG before the
action inside the same open; without it the action runs unconfigured (SEND
and RECV then fail with ENODEV).  If the hub session is rebuilt (MCU reset,
OTA) the MCU forgets the UART3 configuration; run CONFIG again.
"""

from __future__ import annotations

import argparse
import ctypes
import errno
import fcntl
import os
import struct
import sys

DEFAULT_DEVICE = "/dev/m5io-hubdev"

# ---- <asm-generic/ioctl.h> encoding (arm64/x86 share it) -----------------
IOC_NONE = 0
IOC_WRITE = 1
IOC_READ = 2
IOC_NRSHIFT = 0
IOC_TYPESHIFT = 8
IOC_SIZESHIFT = 16
IOC_DIRSHIFT = 30
IOC_MAGIC = ord("M")


def _ioc(direction: int, nr: int, size: int) -> int:
    return ((direction << IOC_DIRSHIFT) | (IOC_MAGIC << IOC_TYPESHIFT)
            | (nr << IOC_NRSHIFT) | (size << IOC_SIZESHIFT))


def _iowr(nr: int, fmt: str) -> int:
    return _ioc(IOC_READ | IOC_WRITE, nr, struct.calcsize(fmt))


def _io(nr: int) -> int:
    return _ioc(IOC_NONE, nr, 0)


# ---- structure layouts (little endian, natural alignment, no padding) ----
INFO_FMT = "<IIII"            # abi_version, capabilities, reserved[2]
OTA_FMT = "<QIIIIIHBB"        # struct m5io_hub_ota_request (32 B)
FUN_MODE_FMT = "<IIII"        # pin, mode, mode_info, reserved
UART3_CONFIG_FMT = "<IBBBBIII"  # baud, dbit, parity, sbit, reserved0, reserved[3]
UART3_IO_FMT = "<QIIII"       # buf_ptr, buf_len, transferred, timeout_ms, reserved
UART3_STATUS_FMT = "<IIII"    # configured, tx_empty, rx_pending, rx_overflow

IOCTL_HUBDEV_INFO = _iowr(0x00, INFO_FMT)
IOCTL_OTA = _iowr(0x01, OTA_FMT)
IOCTL_GPIO_FUN_MODE = _iowr(0x02, FUN_MODE_FMT)
IOCTL_UART3_CONFIG = _iowr(0x03, UART3_CONFIG_FMT)
IOCTL_UART3_SEND = _iowr(0x04, UART3_IO_FMT)
IOCTL_UART3_RECV = _iowr(0x05, UART3_IO_FMT)
IOCTL_UART3_STATUS = _iowr(0x06, UART3_STATUS_FMT)
IOCTL_UART3_STOP_TX = _io(0x07)
IOCTL_UART3_START_TX = _io(0x08)
IOCTL_UART3_STOP_RX = _io(0x09)
IOCTL_UART3_RESET = _io(0x0A)

ABI_VERSION = 1
CAP_NAMES = {0: "OTA", 1: "GPIO_FUN_MODE", 2: "UART3"}
NGPIO = 21
IO_MAX = 4096
RECV_TIMEOUT_MAX_MS = 60000
FUN_MODES = {"native": 0, "gpio": 1}

IOCTLS = {
    "HUBDEV_INFO": IOCTL_HUBDEV_INFO,
    "OTA": IOCTL_OTA,
    "GPIO_FUN_MODE": IOCTL_GPIO_FUN_MODE,
    "UART3_CONFIG": IOCTL_UART3_CONFIG,
    "UART3_SEND": IOCTL_UART3_SEND,
    "UART3_RECV": IOCTL_UART3_RECV,
    "UART3_STATUS": IOCTL_UART3_STATUS,
    "UART3_STOP_TX": IOCTL_UART3_STOP_TX,
    "UART3_START_TX": IOCTL_UART3_START_TX,
    "UART3_STOP_RX": IOCTL_UART3_STOP_RX,
    "UART3_RESET": IOCTL_UART3_RESET,
}


def _addr(buf: bytearray) -> int:
    """Address of a bytearray; the caller keeps ``buf`` alive across ioctl."""
    return ctypes.addressof(ctypes.c_char.from_buffer(buf))


def _ioctl(fd: int, cmd: int, fmt: str | None = None, *values: int):
    if fmt is None:
        fcntl.ioctl(fd, cmd, 0)
        return None
    arg = bytearray(struct.pack(fmt, *values))
    fcntl.ioctl(fd, cmd, arg, True)
    return struct.unpack(fmt, arg)


def _ioctl_keep(fd: int, cmd: int, fmt: str, *values: int):
    """Like _ioctl but returns (errno or 0, unpacked struct) for STATUS."""
    arg = bytearray(struct.pack(fmt, *values))
    try:
        fcntl.ioctl(fd, cmd, arg, True)
        err = 0
    except OSError as exc:
        err = exc.errno or errno.EIO
    return err, struct.unpack(fmt, arg)


def open_device(path: str) -> int:
    try:
        return os.open(path, os.O_RDWR | os.O_CLOEXEC)
    except OSError as exc:
        if exc.errno == errno.EBUSY:
            raise SystemExit(f"error: {path} is busy (single opener; another "
                             "hubdev user or OTA tool holds it)") from exc
        raise SystemExit(f"error: cannot open {path}: {exc}") from exc


def parse_hex(text: str) -> bytes:
    if text == "-":
        return sys.stdin.buffer.read()
    cleaned = text.replace(" ", "").replace(":", "")
    if cleaned.lower().startswith("0x"):
        cleaned = cleaned[2:]
    try:
        return bytes.fromhex(cleaned)
    except ValueError as exc:
        raise SystemExit(f"error: bad hex data: {exc}") from exc


# ---- subcommands ---------------------------------------------------------

def cmd_info(fd: int, _args) -> int:
    abi, caps, _r0, _r1 = _ioctl(fd, IOCTL_HUBDEV_INFO, INFO_FMT, 0, 0, 0, 0)
    names = [n for bit, n in CAP_NAMES.items() if caps & (1 << bit)]
    print(f"abi_version={abi} capabilities=0x{caps:08x} ({'|'.join(names) or '-'})")
    if abi != ABI_VERSION:
        print(f"warning: tool targets ABI {ABI_VERSION}", file=sys.stderr)
    return 0


def cmd_funmode(fd: int, args) -> int:
    if not 0 <= args.pin < NGPIO:
        raise SystemExit(f"error: pin must be 0..{NGPIO - 1}")
    mode = FUN_MODES[args.mode]
    _pin, _mode, mode_info, _r = _ioctl(fd, IOCTL_GPIO_FUN_MODE, FUN_MODE_FMT,
                                        args.pin, mode, 0, 0)
    print(f"pin={args.pin} mode={args.mode}({mode}) mode_info={mode_info}")
    return 0


def uart3_config(fd: int, args) -> None:
    _ioctl(fd, IOCTL_UART3_CONFIG, UART3_CONFIG_FMT, args.baud, args.dbit,
           args.parity, args.sbit, 0, 0, 0, 0)
    print(f"uart3 configured: {args.baud} {args.dbit}"
          f"{'NEO'[args.parity]}{args.sbit}", file=sys.stderr)


def uart3_send(fd: int, data: bytes) -> int:
    total = 0
    for off in range(0, len(data), IO_MAX):
        chunk = bytearray(data[off:off + IO_MAX])
        res = _ioctl(fd, IOCTL_UART3_SEND, UART3_IO_FMT, _addr(chunk),
                     len(chunk), 0, 0, 0)
        total += res[2]
    return total


def uart3_recv(fd: int, max_len: int, timeout_s: float) -> bytes:
    timeout_ms = int(round(timeout_s * 1000))
    if not 0 <= timeout_ms <= RECV_TIMEOUT_MAX_MS:
        raise SystemExit(f"error: --timeout must be 0..{RECV_TIMEOUT_MAX_MS // 1000} s")
    if not 1 <= max_len <= IO_MAX:
        raise SystemExit(f"error: --max must be 1..{IO_MAX}")
    buf = bytearray(max_len)
    try:
        res = _ioctl(fd, IOCTL_UART3_RECV, UART3_IO_FMT, _addr(buf), max_len,
                     0, timeout_ms, 0)
    except OSError as exc:
        if exc.errno in (errno.EAGAIN, errno.ETIMEDOUT):
            return b""
        raise
    return bytes(buf[:res[2]])


def uart3_status(fd: int) -> int:
    err, (conf, tx_empty, pending, overflow) = _ioctl_keep(
        fd, IOCTL_UART3_STATUS, UART3_STATUS_FMT, 0, 0, 0, 0)
    tx = str(tx_empty) if not err else f"? ({os.strerror(err)})"
    print(f"configured={conf} tx_empty={tx} rx_pending={pending} "
          f"rx_overflow={overflow}")
    return 1 if err else 0


def print_rx(data: bytes, as_hex: bool) -> None:
    if as_hex:
        print(data.hex())
    else:
        sys.stdout.buffer.write(data)
        sys.stdout.buffer.flush()


def cmd_uart3(fd: int, args) -> int:
    if args.baud is not None:
        uart3_config(fd, args)
    action = args.action
    if action == "config":
        if args.baud is None:
            raise SystemExit("error: uart3 config needs --baud")
        if args.hold:
            print("holding device open; Ctrl-C to release (UART3 resets)",
                  file=sys.stderr)
            try:
                while True:
                    data = uart3_recv(fd, IO_MAX, 1.0)
                    if data:
                        print_rx(data, args.hex)
            except KeyboardInterrupt:
                pass
        return 0
    if action == "send":
        sent = uart3_send(fd, parse_hex(args.data))
        print(f"sent {sent} bytes", file=sys.stderr)
        return 0
    if action == "recv":
        data = uart3_recv(fd, args.max, args.timeout)
        print_rx(data, args.hex)
        print(f"received {len(data)} bytes", file=sys.stderr)
        return 0 if data else 1
    if action == "loop":
        payload = parse_hex(args.data)
        uart3_send(fd, payload)
        got = bytearray()
        while len(got) < len(payload):
            chunk = uart3_recv(fd, min(IO_MAX, len(payload) - len(got)),
                               args.timeout)
            if not chunk:
                break
            got += chunk
        print(f"tx={payload.hex()} rx={bytes(got).hex()}")
        return 0 if bytes(got) == payload else 1
    if action == "status":
        return uart3_status(fd)
    simple = {
        "stop-tx": IOCTL_UART3_STOP_TX,
        "start-tx": IOCTL_UART3_START_TX,
        "stop-rx": IOCTL_UART3_STOP_RX,
        "reset": IOCTL_UART3_RESET,
    }
    _ioctl(fd, simple[action])
    print(f"uart3 {action}: ok", file=sys.stderr)
    return 0


def cmd_ioctls(_fd, _args) -> int:
    for name, value in IOCTLS.items():
        print(f"{name} 0x{value:08x}")
    return 0


def parse_args(argv=None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Control /dev/m5io-hubdev (OTA info, GPIO fun mode, UART3).",
        epilog=__doc__.split("::", 1)[1] if "::" in __doc__ else None,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("-d", "--device", default=DEFAULT_DEVICE,
                        help=f"hubdev node (default: {DEFAULT_DEVICE})")
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("info", help="print ABI version and capability bits")
    sub.add_parser("ioctls", help="print ioctl numbers (no device access)")

    p = sub.add_parser("funmode", help="switch MCU pin mux (native/gpio)")
    p.add_argument("pin", type=int, help=f"logical pin 0..{NGPIO - 1}")
    p.add_argument("mode", choices=sorted(FUN_MODES))

    p = sub.add_parser("uart3", help="UART3 (port 3 / DATA CH11) bridge")
    p.add_argument("--baud", type=int, help="CONFIG first: 1200..1000000")
    p.add_argument("--dbit", type=int, choices=(7, 8), default=8)
    p.add_argument("--parity", type=int, choices=(0, 1, 2), default=0,
                   help="0=none 1=even 2=odd")
    p.add_argument("--sbit", type=int, choices=(1, 2), default=1)
    p.add_argument("--hex", action="store_true",
                   help="print received bytes as hex")
    usub = p.add_subparsers(dest="action", required=True)
    c = usub.add_parser("config", help="CONFIG only (needs --baud)")
    c.add_argument("--hold", action="store_true",
                   help="stay open and dump RX until Ctrl-C")
    s = usub.add_parser("send", help="send hex bytes, or '-' for stdin")
    s.add_argument("data")
    r = usub.add_parser("recv", help="read from the driver RX buffer")
    r.add_argument("--timeout", type=float, default=0.5, help="seconds, 0=non-blocking")
    r.add_argument("--max", type=int, default=256, help=f"max bytes 1..{IO_MAX}")
    lp = usub.add_parser("loop", help="send then read back the same length")
    lp.add_argument("data")
    lp.add_argument("--timeout", type=float, default=1.0)
    for name in ("status", "stop-tx", "start-tx", "stop-rx", "reset"):
        usub.add_parser(name)
    return parser.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    if args.command == "ioctls":
        return cmd_ioctls(None, args)
    if sys.platform != "linux":
        print("error: requires Linux", file=sys.stderr)
        return 2
    handler = {"info": cmd_info, "funmode": cmd_funmode, "uart3": cmd_uart3}
    fd = open_device(args.device)
    try:
        return handler[args.command](fd, args)
    except OSError as exc:
        print(f"error: {args.command}: {exc}", file=sys.stderr)
        return 1
    finally:
        os.close(fd)


if __name__ == "__main__":
    raise SystemExit(main())

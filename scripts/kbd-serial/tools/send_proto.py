#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
#
# SPDX-License-Identifier: MIT
# -*- coding: utf-8 -*-
"""Send PROTOCOL v1 frames to a serial port (manual / integration testing).

Examples::

    # Fake sender on a pty pair, e.g. created with:
    #   socat -d -d pty,raw,echo=0 pty,raw,echo=0
    # Run cz_serial_kbd.py against one end and send to the other.
    python3 tools/send_proto.py --port /dev/pts/3 key 30 1   # KEY_A press
    python3 tools/send_proto.py --port /dev/pts/3 key 30 0   # KEY_A release
    python3 tools/send_proto.py --port /dev/pts/3 chord      # Shift+A demo
    python3 tools/send_proto.py --port /dev/pts/3 seq        # demo sequence

    # Inject into the real Grove port.  Only use this while the Cardputer-ADV
    # is disconnected or idle: two transmitters on the same UART would collide.
    # Keep cz-kbd-serial.service running to verify the full RX -> inject path.
    sudo python3 tools/send_proto.py --port /dev/ttyS0 key 30 1
    sudo python3 tools/send_proto.py --port /dev/ttyS0 key 30 0
    sudo python3 tools/send_proto.py --port /dev/ttyS0 hello
    sudo python3 tools/send_proto.py --port /dev/ttyS0 status

This tool only writes serial frames; it does not touch /dev/cz_kbd_inject.
"""

import argparse
import os
import sys
import time

try:
    import serial
except ImportError:
    serial = None

# Reuse the daemon's protocol implementation (single source of truth).
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import cz_serial_kbd as kbd  # noqa: E402


def open_port(path, baud):
    if serial is None:
        raise SystemExit("pyserial required (apt install python3-serial)")
    return serial.Serial(path, baudrate=baud, timeout=0.2)


def send(port, data, pause=0.05):
    port.write(data)
    port.flush()
    time.sleep(pause)


def main(argv=None):
    parser = argparse.ArgumentParser(description="send ADV->CZ protocol v1 frames")
    parser.add_argument("--port", default="/dev/ttyS0",
                        help="serial port (default: /dev/ttyS0)")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--pause", type=float, default=0.05,
                        help="delay after each frame in seconds (0.05)")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_key = sub.add_parser("key", help="send one KEY_EVENT")
    p_key.add_argument("keycode", type=int)
    p_key.add_argument("value", type=int, choices=(0, 1, 2))

    sub.add_parser("hello", help="send HELLO (proto 1, fw 2.1, layout=cz)")
    sub.add_parser("status", help="send STATUS (proto 1, idle)")
    p_text = sub.add_parser("text", help="send TEXT")
    p_text.add_argument("text")
    p_raw = sub.add_parser("raw", help="send raw hex bytes")
    p_raw.add_argument("hex")
    sub.add_parser("chord", help="Shift+A press/release demo")
    sub.add_parser("seq", help="demo sequence (A, Shift+A, PLAYPAUSE, RIGHT)")

    args = parser.parse_args(argv)
    port = open_port(args.port, args.baud)
    try:
        if args.cmd == "key":
            send(port, kbd.build_key_frame(args.keycode, args.value), args.pause)
        elif args.cmd == "hello":
            # Current Cardputer-ADV firmware v2.1: proto=1, fw=2.1, layout=cz.
            send(port, kbd.build_frame(kbd.TYPE_HELLO, bytes([1, 2, 1, 0])),
                 args.pause)
        elif args.cmd == "status":
            send(port, kbd.build_frame(kbd.TYPE_STATUS,
                                       bytes([1, 0, 0, 0, 0, 0, 0, 0])),
                 args.pause)
        elif args.cmd == "text":
            send(port, kbd.build_frame(kbd.TYPE_TEXT,
                                       args.text.encode()[:32]), args.pause)
        elif args.cmd == "raw":
            send(port, bytes.fromhex(args.hex), args.pause)
        elif args.cmd == "chord":
            for code, value in ((42, 1), (30, 1), (30, 0), (42, 0)):
                send(port, kbd.build_key_frame(code, value), args.pause)
        elif args.cmd == "seq":
            for code, value in ((30, 1), (30, 0), (42, 1), (30, 1), (30, 0),
                                (42, 0), (164, 1), (164, 0), (106, 1),
                                (106, 0)):
                send(port, kbd.build_key_frame(code, value), args.pause)
    finally:
        port.close()
    print(">> sent %s frame(s) to %s @ %d" % (args.cmd, args.port, args.baud))
    return 0


if __name__ == "__main__":
    sys.exit(main())

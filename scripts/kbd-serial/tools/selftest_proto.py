#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
#
# SPDX-License-Identifier: MIT
# -*- coding: utf-8 -*-
"""Host-side self-test for the CardputerZero Grove serial keyboard receiver.

Runs on any Linux host with Python 3; no CardputerZero hardware and no
/dev/cz_kbd_inject are needed.  It covers:

  * PROTOCOL.md CRC self-check vectors and example frames (byte-exact)
  * FrameParser: split frames, garbage resync, bad CRC, invalid LEN
  * Receiver: KEY_EVENT injection bookkeeping, unknown TYPE, HELLO/STATUS/TEXT
  * STATUS log-noise fix: uptime_ms alone is not a state change; unchanged
    STATUS logs at most every 60 s, changed STATUS logs immediately, and
    --debug still logs every full frame
  * MiscInjector 3-byte record ABI
  * release-held-keys on shutdown
  * optional pty end-to-end smoke test: fake serial pty -> daemon -> 3-byte
    records written to a temporary injection file, including SIGTERM release
    of held keys and STATUS log quietness.  Skipped with --no-pty or when
    pyserial is not installed.

Usage:
    python3 tools/selftest_proto.py
    python3 tools/selftest_proto.py --no-pty
"""

import argparse
import logging
import os
import pty
import shutil
import signal
import struct
import subprocess
import sys
import tempfile
import time
import tty

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

import cz_serial_kbd as kbd  # noqa: E402

KEY_A = 30
KEY_B = 48
KEY_C = 46
KEY_D = 32
KEY_LEFTSHIFT = 42
KEY_RIGHT = 106
KEY_PLAYPAUSE = 164


# ---------------------------------------------------------------------------
# tiny test harness
# ---------------------------------------------------------------------------
class Report:
    def __init__(self):
        self.checks = []
        self.failures = []

    def check(self, name, ok, detail=""):
        self.checks.append((name, ok, detail))
        suffix = (" -- " + detail) if detail and not ok else ""
        print("  [%s] %s%s" % ("PASS" if ok else "FAIL", name, suffix))
        if not ok:
            self.failures.append((name, detail))

    def skip(self, name, reason):
        print("  [SKIP] %s (%s)" % (name, reason))

    def ok(self):
        return not self.failures


class ListHandler(logging.Handler):
    def __init__(self):
        super().__init__()
        self.lines = []

    def emit(self, record):
        self.lines.append(self.format(record))


class FakeInjector:
    def __init__(self):
        self.events = []
        self.fail = False
        self.closed = False

    def inject(self, keycode, value):
        if self.fail:
            return False
        self.events.append((keycode, value))
        return True

    def status(self):
        return "fake open=True"

    def close(self):
        self.closed = True


class FakeArgs:
    def __init__(self, debug=False, stats_interval=60.0):
        self.debug = debug
        self.stats_interval = stats_interval


def capture_status_logs(receiver, frames, debug=False):
    """Feed frames to a receiver and return captured log lines."""
    logger = logging.getLogger("cz-kbd-serial")
    old_level = logger.level
    old_propagate = logger.propagate
    handler = ListHandler()
    handler.setFormatter(logging.Formatter("%(levelname)s %(message)s"))
    logger.addHandler(handler)
    logger.setLevel(logging.DEBUG if debug else logging.INFO)
    logger.propagate = False
    try:
        for data in frames:
            for msg_type, payload in receiver.parser.feed(data):
                receiver.handle_frame(msg_type, payload)
    finally:
        logger.removeHandler(handler)
        logger.setLevel(old_level)
        logger.propagate = old_propagate
    return handler.lines


def status_frame(layout=0, layer=0, keys_held=0, uptime_ms=0, proto=1):
    payload = bytes([proto, layout, layer, keys_held]) + struct.pack(
        "<I", uptime_ms)
    return kbd.build_frame(kbd.TYPE_STATUS, payload)


# ---------------------------------------------------------------------------
# static checks
# ---------------------------------------------------------------------------
def test_vectors(report):
    report.check(
        "CRC self-check vector 03 01 1E 00 01 -> 0x39",
        kbd.crc8(bytes.fromhex("03 01 1e 00 01")) == 0x39)
    report.check(
        "CRC self-check vector 03 01 1E 00 00 -> 0x3E",
        kbd.crc8(bytes.fromhex("03 01 1e 00 00")) == 0x3E)

    expected = {
        "KEY_A press": (kbd.build_key_frame(KEY_A, 1),
                        "a55a03011e000139"),
        "KEY_A release": (kbd.build_key_frame(KEY_A, 0),
                          "a55a03011e00003e"),
        "KEY_A repeat": (kbd.build_key_frame(KEY_A, 2),
                         "a55a03011e000230"),
        "KEY_LEFTSHIFT press": (kbd.build_key_frame(KEY_LEFTSHIFT, 1),
                                "a55a03012a000173"),
        "KEY_PLAYPAUSE press": (kbd.build_key_frame(KEY_PLAYPAUSE, 1),
                                "a55a0301a4000154"),
        "HELLO proto=1 fw=0.1 layout=0": (
            kbd.build_frame(kbd.TYPE_HELLO, bytes([1, 0, 1, 0])),
            "a55a04030100010001"),
        "HELLO proto=1 fw=2.1 layout=0": (
            kbd.build_frame(kbd.TYPE_HELLO, bytes([1, 2, 1, 0])),
            "a55a040301020100d7"),
        "STATUS proto=1 idle": (
            kbd.build_frame(kbd.TYPE_STATUS, bytes([1, 0, 0, 0, 0, 0, 0, 0])),
            "a55a08020100000000000000a8"),
        "TEXT hello": (
            kbd.build_frame(kbd.TYPE_TEXT, b"hello"),
            "a55a050468656c6c6f9c"),
    }
    for name, (frame, want_hex) in expected.items():
        report.check("frame vector %s" % name,
                     frame.hex() == want_hex,
                     "got %s want %s" % (frame.hex(), want_hex))

    report.check(
        "parse_hello v2.1 layout=cz",
        kbd.parse_hello(bytes([1, 2, 1, 0])) ==
        dict(proto=1, fw_major=2, fw_minor=1, layout=0))
    report.check("parse_hello rejects short payload",
                 kbd.parse_hello(bytes([1, 2, 1])) is None)
    report.check(
        "parse_status uptime_ms little-endian",
        kbd.parse_status(bytes([1, 0, 4, 1, 0xe8, 0x03, 0, 0])) ==
        dict(proto=1, layout=0, layer=4, keys_held=1, uptime_ms=1000))
    report.check("parse_status rejects short payload",
                 kbd.parse_status(bytes(7)) is None)


def test_parser(report):
    # split frame byte by byte
    p = kbd.FrameParser()
    good = kbd.build_key_frame(KEY_A, 1)
    out = []
    for byte in good:
        out.extend(p.feed(bytes([byte])))
    report.check("FrameParser handles byte-by-byte split frame",
                 out == [(kbd.TYPE_KEY, struct.pack("<HB", KEY_A, 1))],
                 "got %r" % (out,))

    # garbage before a frame
    p = kbd.FrameParser()
    garbage = b"\x00\x11\x22\x33"
    out = p.feed(garbage + good)
    report.check("FrameParser resyncs after garbage",
                 out == [(kbd.TYPE_KEY, struct.pack("<HB", KEY_A, 1))] and
                 p.dropped_bytes == len(garbage) and p.good == 1,
                 "out=%r dropped=%d" % (out, p.dropped_bytes))

    # bad CRC frame dropped, following frame still parsed
    p = kbd.FrameParser()
    bad = bytearray(kbd.build_key_frame(KEY_C, 1))
    bad[-1] ^= 0xFF
    follow = kbd.build_key_frame(KEY_D, 1)
    out = p.feed(bytes(bad) + follow)
    report.check(
        "FrameParser drops bad CRC and parses next frame",
        out == [(kbd.TYPE_KEY, struct.pack("<HB", KEY_D, 1))] and
        p.crc_errors == 1 and p.good == 1,
        "out=%r crc_err=%d" % (out, p.crc_errors))

    # invalid LEN values (0 and > LEN_MAX) resync to the next valid frame
    p = kbd.FrameParser()
    out = p.feed(b"\xa5\x5a\x00\x01" + good + b"\xa5\x5a\x31\x01" + good)
    report.check(
        "FrameParser rejects invalid LEN and resyncs",
        out == [(kbd.TYPE_KEY, struct.pack("<HB", KEY_A, 1))] * 2 and
        p.len_errors >= 1 and p.good == 2,
        "out=%r len_err=%d" % (out, p.len_errors))

    # invalid LEN must not consume the following valid frame
    p = kbd.FrameParser()
    out = p.feed(b"\xa5\x5a\x31\x01" + good)
    report.check("FrameParser LEN error drops only one byte",
                 out == [(kbd.TYPE_KEY, struct.pack("<HB", KEY_A, 1))],
                 "out=%r" % (out,))


def test_receiver(report):
    # KEY_EVENT injection and held-key bookkeeping
    inj = FakeInjector()
    r = kbd.Receiver(FakeArgs(), inj)
    lines = capture_status_logs(
        r, [kbd.build_key_frame(KEY_A, 1), kbd.build_key_frame(KEY_A, 0)])
    report.check("KEY_EVENT press/release injected in order",
                 inj.events == [(KEY_A, 1), (KEY_A, 0)],
                 "got %r" % (inj.events,))
    report.check("held-key set empty after release", not r.pressed)
    report.check("KEY events logged",
                 sum("KEY KEY_A(30)" in line for line in lines) == 2,
                 "lines=%r" % (lines,))

    # bad payload lengths and invalid value are ignored
    inj = FakeInjector()
    r = kbd.Receiver(FakeArgs(), inj)
    r.handle_frame(kbd.TYPE_KEY, b"\x1e\x00")
    r.handle_frame(kbd.TYPE_KEY, struct.pack("<HB", KEY_A, 3))
    report.check("malformed KEY frames ignored", inj.events == [] and
                 r.key_events == 0)

    # unknown TYPE: counted, does not produce injection
    inj = FakeInjector()
    r = kbd.Receiver(FakeArgs(), inj)
    r.handle_frame(0x28, b"\x01\x02\x03")
    report.check("unknown TYPE counted and ignored",
                 r.parser.unknown_types == 1 and inj.events == [])

    # STATUS log-noise fix (debug off)
    inj = FakeInjector()
    r = kbd.Receiver(FakeArgs(debug=False), inj)
    lines = capture_status_logs(r, [
        status_frame(uptime_ms=1000),
        status_frame(uptime_ms=2000),
        status_frame(uptime_ms=3000),
    ])
    status_lines = [line for line in lines if "STATUS " in line]
    report.check(
        "STATUS: uptime_ms-only changes log once (not every second)",
        len(status_lines) == 1 and "uptime_ms=1000" in status_lines[0],
        "lines=%r" % (status_lines,))

    lines = capture_status_logs(r, [
        status_frame(layer=0x04, keys_held=1, uptime_ms=4000),
        status_frame(layer=0x04, keys_held=1, uptime_ms=5000),
    ])
    status_lines = [line for line in lines if "STATUS " in line]
    report.check(
        "STATUS: real state change logs immediately with (changed)",
        len(status_lines) == 1 and "(changed)" in status_lines[0] and
        "layer=0x04 keys_held=1" in status_lines[0],
        "lines=%r" % (status_lines,))

    r.last_status_log -= kbd.STATUS_LOG_INTERVAL + 1.0
    lines = capture_status_logs(r, [
        status_frame(layer=0x04, keys_held=1, uptime_ms=6000)])
    status_lines = [line for line in lines if "STATUS " in line]
    report.check(
        "STATUS: unchanged state still logs every 60 s",
        len(status_lines) == 1 and "(changed)" not in status_lines[0],
        "lines=%r" % (status_lines,))

    # debug mode keeps every STATUS frame with full info
    r = kbd.Receiver(FakeArgs(debug=True), FakeInjector())
    lines = capture_status_logs(r, [
        status_frame(uptime_ms=1000),
        status_frame(uptime_ms=2000),
        status_frame(uptime_ms=3000),
    ], debug=True)
    status_lines = [line for line in lines if "STATUS " in line]
    report.check(
        "STATUS: --debug logs every frame with uptime_ms",
        len(status_lines) == 3 and
        all("uptime_ms=" in line for line in status_lines),
        "lines=%r" % (status_lines,))

    # HELLO v2.1 and TEXT
    inj = FakeInjector()
    r = kbd.Receiver(FakeArgs(), inj)
    lines = capture_status_logs(r, [
        kbd.build_frame(kbd.TYPE_HELLO, bytes([1, 2, 1, 0])),
        kbd.build_frame(kbd.TYPE_TEXT, b"hi"),
    ])
    report.check("HELLO v2.1 logged",
                 any("HELLO proto=1 fw=2.1 layout=0" in line
                     for line in lines),
                 "lines=%r" % (lines,))
    report.check("TEXT logged", any("TEXT b'hi'" in line for line in lines),
                 "lines=%r" % (lines,))

    # held keys released on shutdown
    inj = FakeInjector()
    r = kbd.Receiver(FakeArgs(), inj)
    r.handle_frame(kbd.TYPE_KEY, kbd.build_key_frame(KEY_A, 1)[4:7])
    r.handle_frame(kbd.TYPE_KEY, kbd.build_key_frame(KEY_RIGHT, 1)[4:7])
    r._release_all("selftest")
    report.check(
        "release-all releases every held key",
        sorted(inj.events) == sorted([
            (KEY_A, 1), (KEY_RIGHT, 1), (KEY_A, 0), (KEY_RIGHT, 0)]) and
        not r.pressed,
        "got %r" % (inj.events,))


def test_injector(report):
    tmpdir = tempfile.mkdtemp(prefix="cz-kbd-injector-")
    try:
        path = os.path.join(tmpdir, "inject.bin")
        open(path, "wb").close()
        inj = kbd.MiscInjector(path, retry_interval=0.0)
        ok = all([
            inj.inject(KEY_A, 1),
            inj.inject(KEY_A, 0),
            inj.inject(KEY_PLAYPAUSE, 2),
        ])
        inj.close()
        with open(path, "rb") as handle:
            data = handle.read()
        report.check(
            "MiscInjector writes [u16 LE keycode][u8 value] records",
            ok and data == bytes.fromhex("1e00011e0000a40002"),
            "got %s" % data.hex())
    finally:
        shutil.rmtree(tmpdir, ignore_errors=True)

    missing = os.path.join(tempfile.gettempdir(),
                           "cz-kbd-inject-does-not-exist")
    try:
        os.unlink(missing)
    except OSError:
        pass
    inj = kbd.MiscInjector(missing, retry_interval=0.0)
    ok = inj.inject(KEY_A, 1)
    report.check(
        "MiscInjector reports failure and retries when node is missing",
        ok is False and inj.open_errors == 1 and inj.dropped == 1 and
        inj.fd is None)


# ---------------------------------------------------------------------------
# optional pty end-to-end smoke test
# ---------------------------------------------------------------------------
def read_file(path):
    try:
        with open(path, "rb") as handle:
            return handle.read()
    except OSError:
        return b""


def wait_for(predicate, timeout=5.0, interval=0.02):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(interval)
    return predicate()


def run_pty_smoke(report):
    if kbd.serial is None:
        report.skip("pty end-to-end smoke test", "pyserial not installed")
        return

    tmpdir = tempfile.mkdtemp(prefix="cz-kbd-pty-")
    master = slave = None
    proc = None
    logf = None
    try:
        inject_path = os.path.join(tmpdir, "inject.bin")
        open(inject_path, "wb").close()
        log_path = os.path.join(tmpdir, "daemon.log")

        master, slave = pty.openpty()
        tty.setraw(slave)
        slave_name = os.ttyname(slave)

        logf = open(log_path, "wb")
        cmd = [
            sys.executable, os.path.join(ROOT, "cz_serial_kbd.py"),
            "--port", slave_name,
            "--inject", inject_path,
            "--backend", "misc",
            "--read-timeout", "0.1",
            "--reconnect-delay", "0.2",
            "--inject-retry", "0.2",
            "--stats-interval", "60",
        ]
        proc = subprocess.Popen(cmd, stdout=logf, stderr=subprocess.STDOUT,
                                start_new_session=True)

        def log_text():
            return read_file(log_path).decode("utf-8", "replace")

        report.check("pty: daemon opens fake serial port",
                     wait_for(lambda: ("serial: opened %s" % slave_name)
                              in log_text()),
                     "log=%r" % (log_text()[-300:],))

        def send(data, pause=0.05):
            os.write(master, data)
            time.sleep(pause)

        # 1) two frames in one write
        send(kbd.build_key_frame(KEY_A, 1) + kbd.build_key_frame(KEY_A, 0))
        want = bytes.fromhex("1e00011e0000")
        report.check(
            "pty: KEY press/release records written to inject endpoint",
            wait_for(lambda: read_file(inject_path) == want),
            "got %s want %s" % (read_file(inject_path).hex(), want.hex()))

        # 2) frame split across writes
        frame = kbd.build_key_frame(KEY_LEFTSHIFT, 1)
        os.write(master, frame[:3])
        time.sleep(0.05)
        os.write(master, frame[3:])
        time.sleep(0.05)
        send(kbd.build_key_frame(KEY_LEFTSHIFT, 0))
        want += bytes.fromhex("2a00012a0000")
        report.check(
            "pty: split frame reassembled and injected",
            wait_for(lambda: read_file(inject_path) == want),
            "got %s want %s" % (read_file(inject_path).hex(), want.hex()))

        # 3) garbage + bad CRC must not add records; next good frame must
        bad = bytearray(kbd.build_key_frame(KEY_C, 1))
        bad[-1] ^= 0xFF
        send(b"\x00\x11\x22\x33" + bytes(bad) + kbd.build_key_frame(KEY_D, 1))
        want += bytes.fromhex("200001")
        report.check(
            "pty: garbage and bad CRC dropped, next key injected",
            wait_for(lambda: read_file(inject_path) == want),
            "got %s want %s" % (read_file(inject_path).hex(), want.hex()))
        send(kbd.build_key_frame(KEY_D, 0))
        want += bytes.fromhex("200000")
        wait_for(lambda: read_file(inject_path) == want)
        report.check("pty: KEY_D release injected",
                     read_file(inject_path) == want,
                     "got %s" % read_file(inject_path).hex())

        # 4) STATUS log quietness in the real daemon
        mark = len(log_text())
        for uptime in (1000, 2000, 3000):
            send(status_frame(uptime_ms=uptime))
        time.sleep(0.3)
        new_lines = log_text()[mark:].splitlines()
        status_lines = [ln for ln in new_lines if "STATUS " in ln]
        report.check(
            "pty: 3 uptime-only STATUS frames produce 1 log line",
            len(status_lines) == 1,
            "lines=%r" % (status_lines,))

        mark = len(log_text())
        send(status_frame(layer=0x04, keys_held=1, uptime_ms=4000))
        time.sleep(0.3)
        status_lines = [ln for ln in log_text()[mark:].splitlines()
                        if "STATUS " in ln]
        report.check(
            "pty: STATUS state change logs immediately",
            len(status_lines) == 1 and "(changed)" in status_lines[0],
            "lines=%r" % (status_lines,))

        mark = len(log_text())
        send(status_frame(layer=0x04, keys_held=1, uptime_ms=5000))
        time.sleep(0.3)
        status_lines = [ln for ln in log_text()[mark:].splitlines()
                        if "STATUS " in ln]
        report.check("pty: unchanged STATUS does not re-log within 60 s",
                     not status_lines, "lines=%r" % (status_lines,))

        # 5) HELLO v2.1 and TEXT
        mark = len(log_text())
        send(kbd.build_frame(kbd.TYPE_HELLO, bytes([1, 2, 1, 0])))
        send(kbd.build_frame(kbd.TYPE_TEXT, b"hi"))
        time.sleep(0.3)
        new_text = log_text()[mark:]
        report.check("pty: HELLO v2.1 logged",
                     "HELLO proto=1 fw=2.1 layout=0" in new_text,
                     "tail=%r" % (new_text[-300:],))
        report.check("pty: TEXT logged", "TEXT b'hi'" in new_text,
                     "tail=%r" % (new_text[-300:],))

        # 6) held key released on SIGTERM
        send(kbd.build_key_frame(KEY_RIGHT, 1))
        want += bytes.fromhex("6a0001")
        report.check("pty: KEY_RIGHT press injected",
                     wait_for(lambda: read_file(inject_path) == want),
                     "got %s want %s" % (read_file(inject_path).hex(),
                                         want.hex()))
        proc.send_signal(signal.SIGTERM)
        try:
            rc = proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            proc.kill()
            rc = proc.wait(timeout=2.0)
            report.check("pty: daemon exits on SIGTERM", False,
                         "timed out and was killed")
        else:
            report.check("pty: daemon exits cleanly on SIGTERM", rc == 0,
                         "exit=%r" % (rc,))
        want += bytes.fromhex("6a0000")
        report.check(
            "pty: held KEY_RIGHT released on SIGTERM",
            wait_for(lambda: read_file(inject_path) == want, timeout=2.0),
            "got %s want %s" % (read_file(inject_path).hex(), want.hex()))
        final_log = log_text()
        report.check("pty: shutdown logged",
                     "receiver stopping" in final_log and
                     "final: bytes=" in final_log,
                     "tail=%r" % (final_log[-400:],))
    finally:
        if proc is not None and proc.poll() is None:
            proc.kill()
            try:
                proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                pass
        if logf is not None:
            logf.close()
        for fd in (master, slave):
            if fd is not None:
                try:
                    os.close(fd)
                except OSError:
                    pass
        shutil.rmtree(tmpdir, ignore_errors=True)


# ---------------------------------------------------------------------------
# main
# ---------------------------------------------------------------------------
def main(argv=None):
    parser = argparse.ArgumentParser(
        description="host-side self-test for cz_serial_kbd.py")
    parser.add_argument("--no-pty", action="store_true",
                        help="skip the pty end-to-end smoke test")
    args = parser.parse_args(argv)

    # Keep expected warnings from the negative tests out of the console.
    logging.getLogger("cz-kbd-serial").addHandler(logging.NullHandler())

    report = Report()
    print(">> kbd-serial host self-test")
    for title, fn in (("protocol vectors", test_vectors),
                      ("frame parser", test_parser),
                      ("receiver", test_receiver),
                      ("injector ABI", test_injector)):
        print("-- %s" % title)
        fn(report)
    if not args.no_pty:
        print("-- pty end-to-end smoke test")
        run_pty_smoke(report)

    print("")
    print(">> RESULT: %s (%d checks, %d failures)"
          % ("PASS" if report.ok() else "FAIL", len(report.checks),
             len(report.failures)))
    if report.failures:
        for name, detail in report.failures:
            print("   FAILED: %s -- %s" % (name, detail))
    return 0 if report.ok() else 1


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
#
# SPDX-License-Identifier: MIT
# -*- coding: utf-8 -*-
"""CardputerZero receive side of the ADV -> CZ Grove serial keyboard link.

Reads PROTOCOL v1 frames (``A5 5A LEN TYPE PAYLOAD CRC8``) from a serial port
(``/dev/ttyS0`` = Grove UART G14/G15 on CardputerZero) and injects the Linux
``KEY_*`` events they carry into the on-board TCA8418 keypad input device via
``/dev/cz_kbd_inject`` (kernel module ``tca8418_keypad_m5stack`` with the
``m5stack,kbd-inject`` DT property).  Because the injection lands on the
*same* ``input_dev`` as the physical keyboard, APPLaunch (which opens
``/dev/input/by-path/platform-3f804000.i2c-event`` or
``/dev/input/cardputer-zero-internal``) sees remote keys exactly like locally
typed ones.

Fallback: ``--backend uinput`` creates a userspace virtual keyboard via
``/dev/uinput`` (pure ioctl/struct, no python-evdev needed).  APPLaunch does
not open that device by default; see README.md in this directory.

Only the Python standard library plus pyserial (``python3-serial``, already
installed on the CardputerZero image) is used so the file can be copied and
run as-is.

Protocol reference: PROTOCOL.md in this directory.
"""

import argparse
import errno
import logging
import os
import signal
import struct
import sys
import time

try:
    import serial  # pyserial
except ImportError:  # pragma: no cover - diagnostic only
    serial = None

log = logging.getLogger("cz-kbd-serial")

# ---------------------------------------------------------------------------
# PROTOCOL v1 (PROTOCOL.md in this directory)
# ---------------------------------------------------------------------------
SYNC0 = 0xA5
SYNC1 = 0x5A
LEN_MIN = 1
LEN_MAX = 48

TYPE_KEY = 0x01
TYPE_STATUS = 0x02
TYPE_HELLO = 0x03
TYPE_TEXT = 0x04

KEY_RELEASE = 0
KEY_PRESS = 1
KEY_REPEAT = 2

# Without a real state change, a STATUS frame is logged at most this often.
# The ADV sends STATUS once per second with a fresh uptime_ms, so uptime_ms is
# excluded from change detection; otherwise STATUS would log every second.
STATUS_LOG_INTERVAL = 60.0


def crc8(data):
    """CRC-8 poly 0x07, init 0x00, no reflection, xorout 0x00 (M5IO-HUB)."""
    crc = 0x00
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def build_frame(msg_type, payload):
    """Build one wire frame. Exposed for tools/selftest."""
    body = bytes([len(payload), msg_type]) + bytes(payload)
    return bytes([SYNC0, SYNC1]) + body + bytes([crc8(body)])


def build_key_frame(keycode, value):
    return build_frame(TYPE_KEY, struct.pack("<HB", keycode, value))


class FrameParser:
    """Sliding-window frame parser with resync and bad-frame accounting.

    Tolerates arbitrary garbage: finds ``A5 5A``, validates LEN and CRC, and
    on any error drops exactly one byte before searching again (as required by
    the protocol "接收端必须能容忍任意垃圾字节").
    """

    def __init__(self):
        self.buf = bytearray()
        # counters
        self.good = 0
        self.crc_errors = 0
        self.len_errors = 0
        self.resyncs = 0
        self.dropped_bytes = 0
        self.unknown_types = 0

    def feed(self, data):
        """Consume bytes, return list of (type, payload) frames."""
        self.buf.extend(data)
        frames = []
        while True:
            idx = self.buf.find(bytes((SYNC0, SYNC1)))
            if idx < 0:
                # No sync anywhere: keep a trailing 0xA5 (possible split sync).
                keep = 1 if self.buf and self.buf[-1] == SYNC0 else 0
                if len(self.buf) > keep:
                    self.resyncs += 1
                    self.dropped_bytes += len(self.buf) - keep
                    del self.buf[: len(self.buf) - keep]
                break

            if idx > 0:
                self.resyncs += 1
                self.dropped_bytes += idx
                del self.buf[:idx]

            if len(self.buf) < 4:  # need A5 5A LEN TYPE
                break

            plen = self.buf[2]
            if plen < LEN_MIN or plen > LEN_MAX:
                self.len_errors += 1
                self.resyncs += 1
                self.dropped_bytes += 1
                del self.buf[0]
                continue

            # sync(2) + LEN(1) + TYPE(1) + payload + CRC(1)
            need = 5 + plen
            if len(self.buf) < need:
                break

            frame = bytes(self.buf[:need])
            msg_type = frame[3]
            payload = frame[4 : 4 + plen]
            got_crc = frame[4 + plen]
            want_crc = crc8(frame[2 : 4 + plen])  # LEN, TYPE, PAYLOAD
            if got_crc != want_crc:
                self.crc_errors += 1
                self.resyncs += 1
                self.dropped_bytes += 1
                del self.buf[0]
                continue

            self.good += 1
            frames.append((msg_type, payload))
            del self.buf[:need]

        return frames

    def stats(self):
        return (
            "good={good} crc_err={crc_errors} len_err={len_errors} "
            "resync={resyncs} dropped={dropped_bytes} unknown={unknown_types}".format(
                **self.__dict__
            )
        )


# ---------------------------------------------------------------------------
# Injection backends
# ---------------------------------------------------------------------------
class MiscInjector:
    """Inject into the TCA8418 driver via /dev/cz_kbd_inject.

    ABI: 3 bytes per record, ``[u16 keycode LE][u8 value]``.  Device may be
    missing while the module is being (re)loaded; open failures are retried
    with a 1 s backoff instead of exiting, and a failed write closes the fd so
    the next key retries.
    """

    def __init__(self, path, retry_interval=1.0):
        self.path = path
        self.retry_interval = retry_interval
        self.fd = None
        self.next_retry = 0.0
        self.open_errors = 0
        self.write_errors = 0
        self.dropped = 0
        self._last_open_errno = None

    def _open(self):
        if self.fd is not None:
            return True
        now = time.monotonic()
        if now < self.next_retry:
            return False
        try:
            self.fd = os.open(self.path, os.O_WRONLY)
            log.info("inject: opened %s", self.path)
            self._last_open_errno = None
            return True
        except OSError as exc:
            self.open_errors += 1
            self.next_retry = now + self.retry_interval
            if exc.errno != self._last_open_errno or self.open_errors % 60 == 1:
                log.warning("inject: cannot open %s: %s (will retry)",
                            self.path, exc)
            self._last_open_errno = exc.errno
            return False

    def close(self):
        if self.fd is not None:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = None

    def inject(self, keycode, value):
        if not self._open():
            self.dropped += 1
            return False
        try:
            written = os.write(self.fd, struct.pack("<HB", keycode, value))
            if written != 3:
                raise OSError(errno.EIO, "short write %d" % written)
            return True
        except OSError as exc:
            # ENODEV/EIO: module removed/reloaded or device gone -> retry later.
            self.write_errors += 1
            self.dropped += 1
            log.warning("inject: write to %s failed: %s (will reopen)",
                        self.path, exc)
            self.close()
            self.next_retry = time.monotonic() + self.retry_interval
            return False

    def status(self):
        return ("misc path=%s open=%s open_err=%d write_err=%d dropped=%d"
                % (self.path, self.fd is not None, self.open_errors,
                   self.write_errors, self.dropped))


class UinputInjector:
    """B plan: userspace virtual keyboard through /dev/uinput (pure ioctl).

    Does not need python-evdev.  Limit: APPLaunch only opens the built-in
    keyboard path, so it will *not* see these events unless the launcher
    environment is changed (LV_LINUX_KEYBOARD_DEVICE / evdev path), see
    README.md.
    """

    UI_DEV_SETUP = 0x405C5503   # _IOW('U', 3, struct uinput_setup)  (92 bytes)
    UI_SET_EVBIT = 0x40045564   # _IOW('U', 100, int)
    UI_SET_KEYBIT = 0x40045565  # _IOW('U', 101, int)
    UI_DEV_CREATE = 0x5501
    UI_DEV_DESTROY = 0x5502
    EV_SYN, EV_KEY, EV_REP = 0x00, 0x01, 0x14
    SYN_REPORT = 0
    BUS_VIRTUAL = 0x06

    def __init__(self, path="/dev/uinput", name="cz-serial-kbd",
                 retry_interval=1.0):
        self.path = path
        self.name = name
        self.retry_interval = retry_interval
        self.fd = None
        self.next_retry = 0.0
        self.open_errors = 0
        self.write_errors = 0
        self.dropped = 0

    def _open(self):
        if self.fd is not None:
            return True
        now = time.monotonic()
        if now < self.next_retry:
            return False
        try:
            import fcntl
            fd = os.open(self.path, os.O_WRONLY | os.O_NONBLOCK)
            try:
                fcntl.ioctl(fd, self.UI_SET_EVBIT, self.EV_KEY)
                fcntl.ioctl(fd, self.UI_SET_EVBIT, self.EV_SYN)
                for code in range(1, 256):
                    fcntl.ioctl(fd, self.UI_SET_KEYBIT, code)
                setup = struct.pack(
                    "<HHHH80sI", self.BUS_VIRTUAL, 0x0001, 0x0001, 0x0001,
                    self.name.encode("ascii", "replace")[:79], 0)
                fcntl.ioctl(fd, self.UI_DEV_SETUP, setup)
                fcntl.ioctl(fd, self.UI_DEV_CREATE)
            except OSError:
                os.close(fd)
                raise
            self.fd = fd
            log.warning("inject: using uinput fallback device %r on %s",
                        self.name, self.path)
            return True
        except OSError as exc:
            self.open_errors += 1
            self.next_retry = now + self.retry_interval
            log.warning("uinput: cannot create virtual keyboard on %s: %s "
                        "(will retry)", self.path, exc)
            return False

    def close(self):
        if self.fd is not None:
            import fcntl
            try:
                fcntl.ioctl(self.fd, self.UI_DEV_DESTROY)
            except OSError:
                pass
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = None

    def _emit(self, ev_type, code, value):
        # struct input_event (64-bit): timeval{__kernel_ulong_t,__kernel_ulong_t}
        os.write(self.fd, struct.pack("<qqHHi", 0, 0, ev_type, code, value))

    def inject(self, keycode, value):
        if not self._open():
            self.dropped += 1
            return False
        try:
            # value 2 (repeat) is passed through; the input core forwards
            # autorepeat events to handlers without touching key state.
            self._emit(self.EV_KEY, keycode, value)
            self._emit(self.EV_SYN, self.SYN_REPORT, 0)
            return True
        except OSError as exc:
            self.write_errors += 1
            self.dropped += 1
            log.warning("uinput: write failed: %s (will reopen)", exc)
            self.close()
            self.next_retry = time.monotonic() + self.retry_interval
            return False

    def status(self):
        return ("uinput path=%s open=%s open_err=%d write_err=%d dropped=%d"
                % (self.path, self.fd is not None, self.open_errors,
                   self.write_errors, self.dropped))


def make_injector(args):
    if args.backend == "uinput":
        return UinputInjector(path=args.uinput,
                              retry_interval=args.inject_retry)
    if args.backend == "misc":
        return MiscInjector(args.inject, retry_interval=args.inject_retry)
    # auto: prefer the kernel endpoint, fall back to uinput if it is absent
    if os.path.exists(args.inject):
        return MiscInjector(args.inject, retry_interval=args.inject_retry)
    log.warning("auto: %s does not exist, falling back to uinput",
                args.inject)
    return UinputInjector(path=args.uinput, retry_interval=args.inject_retry)


# ---------------------------------------------------------------------------
# Message helpers
# ---------------------------------------------------------------------------
def key_name(keycode):
    """Best-effort Linux KEY_* name for logging (tiny static table)."""
    return KEY_NAMES.get(keycode, "KEY_%d" % keycode)


KEY_NAMES = {
    1: "KEY_ESC", 2: "KEY_1", 3: "KEY_2", 4: "KEY_3", 5: "KEY_4", 6: "KEY_5",
    7: "KEY_6", 8: "KEY_7", 9: "KEY_8", 10: "KEY_9", 11: "KEY_0",
    12: "KEY_MINUS", 13: "KEY_EQUAL", 14: "KEY_BACKSPACE", 15: "KEY_TAB",
    16: "KEY_Q", 17: "KEY_W", 18: "KEY_E", 19: "KEY_R", 20: "KEY_T",
    21: "KEY_Y", 22: "KEY_U", 23: "KEY_I", 24: "KEY_O", 25: "KEY_P",
    26: "KEY_LEFTBRACE", 27: "KEY_RIGHTBRACE", 28: "KEY_ENTER",
    29: "KEY_LEFTCTRL", 30: "KEY_A", 31: "KEY_S", 32: "KEY_D", 33: "KEY_F",
    34: "KEY_G", 35: "KEY_H", 36: "KEY_J", 37: "KEY_K", 38: "KEY_L",
    39: "KEY_SEMICOLON", 40: "KEY_APOSTROPHE", 41: "KEY_GRAVE",
    42: "KEY_LEFTSHIFT", 43: "KEY_BACKSLASH", 44: "KEY_Z", 45: "KEY_X",
    46: "KEY_C", 47: "KEY_V", 48: "KEY_B", 49: "KEY_N", 50: "KEY_M",
    51: "KEY_COMMA", 52: "KEY_DOT", 53: "KEY_SLASH", 54: "KEY_RIGHTSHIFT",
    55: "KEY_KPASTERISK", 56: "KEY_LEFTALT", 57: "KEY_SPACE",
    58: "KEY_CAPSLOCK", 59: "KEY_F1", 60: "KEY_F2", 61: "KEY_F3",
    62: "KEY_F4", 63: "KEY_F5", 64: "KEY_F6", 65: "KEY_F7", 66: "KEY_F8",
    67: "KEY_F9", 68: "KEY_F10", 69: "KEY_NUMLOCK", 70: "KEY_SCROLLLOCK",
    71: "KEY_KP7", 72: "KEY_KP8", 73: "KEY_KP9", 74: "KEY_KPMINUS",
    75: "KEY_KP4", 76: "KEY_KP5", 77: "KEY_KP6", 78: "KEY_KPPLUS",
    79: "KEY_KP1", 80: "KEY_KP2", 81: "KEY_KP3", 82: "KEY_KP0",
    83: "KEY_KPDOT", 86: "KEY_102ND", 87: "KEY_F11", 88: "KEY_F12",
    96: "KEY_KPENTER", 97: "KEY_RIGHTCTRL", 98: "KEY_KPSLASH",
    99: "KEY_SYSRQ", 100: "KEY_RIGHTALT", 102: "KEY_HOME", 103: "KEY_UP",
    104: "KEY_PAGEUP", 105: "KEY_LEFT", 106: "KEY_RIGHT", 107: "KEY_END",
    108: "KEY_DOWN", 109: "KEY_PAGEDOWN", 110: "KEY_INSERT", 111: "KEY_DELETE",
    113: "KEY_MUTE", 114: "KEY_VOLUMEDOWN", 115: "KEY_VOLUMEUP",
    119: "KEY_PAUSE", 125: "KEY_LEFTMETA", 126: "KEY_RIGHTMETA",
    127: "KEY_COMPOSE", 139: "KEY_MENU", 152: "KEY_COFFEE",
    158: "KEY_BACK", 159: "KEY_FORWARD", 161: "KEY_EJECTCD",
    163: "KEY_NEXTSONG", 164: "KEY_PLAYPAUSE", 165: "KEY_PREVIOUSSONG",
    166: "KEY_STOPCD", 173: "KEY_REFRESH", 224: "KEY_BRIGHTNESSDOWN",
    225: "KEY_BRIGHTNESSUP", 240: "KEY_UNKNOWN", 248: "KEY_MICMUTE",
}

KEY_VALUE_NAMES = {KEY_RELEASE: "release", KEY_PRESS: "press",
                   KEY_REPEAT: "repeat"}


def parse_hello(payload):
    if len(payload) != 4:
        return None
    return dict(proto=payload[0], fw_major=payload[1], fw_minor=payload[2],
                layout=payload[3])


def parse_status(payload):
    if len(payload) != 8:
        return None
    return dict(proto=payload[0], layout=payload[1], layer=payload[2],
                keys_held=payload[3],
                uptime_ms=struct.unpack_from("<I", payload, 4)[0])


def status_change_key(info):
    """Fields of a parsed STATUS frame that represent a real state change.

    ``uptime_ms`` is a free-running ADV uptime counter and changes on every
    1 Hz STATUS heartbeat, so it must not take part in change detection.
    """
    return (info["proto"], info["layout"], info["layer"], info["keys_held"])


# ---------------------------------------------------------------------------
# Daemon
# ---------------------------------------------------------------------------
class Receiver:
    def __init__(self, args, injector):
        self.args = args
        self.injector = injector
        self.parser = FrameParser()
        self.pressed = set()      # keycodes currently held *by injection*
        self.bytes_in = 0
        self.keys_injected = 0
        self.key_events = 0
        self.status_frames = 0
        self.hello_frames = 0
        self.text_frames = 0
        self.last_hello = None
        self.last_status = None
        self.last_status_key = None
        self.last_status_log = 0.0
        self.last_stats_log = time.monotonic()
        self.stop = False
        self.ser = None

    # -- logging helpers ---------------------------------------------------
    def _log_stats(self, force=False):
        now = time.monotonic()
        if not force and now - self.last_stats_log < self.args.stats_interval:
            return
        self.last_stats_log = now
        log.info("stats: bytes=%d frames[%s] keys_injected=%d held=%d",
                 self.bytes_in, self.parser.stats(), self.keys_injected,
                 len(self.pressed))
        log.info("stats: %s", self.injector.status())

    # -- message handling --------------------------------------------------
    def handle_frame(self, msg_type, payload):
        if msg_type == TYPE_KEY:
            if len(payload) != 3:
                log.debug("KEY with bad payload length %d, ignored",
                          len(payload))
                return
            keycode, value = struct.unpack("<HB", payload)
            if value > KEY_REPEAT:
                log.debug("KEY %d with invalid value %d, ignored",
                          keycode, value)
                return
            self.key_events += 1
            if self.args.debug or value != KEY_REPEAT:
                log.info("KEY %s(%d) %s", key_name(keycode), keycode,
                         KEY_VALUE_NAMES[value])
            if self.injector.inject(keycode, value):
                self.keys_injected += 1
                if value == KEY_RELEASE:
                    self.pressed.discard(keycode)
                else:
                    self.pressed.add(keycode)
            else:
                # Injection is retried by the injector; keep our bookkeeping
                # consistent with what the host may know: nothing was sent.
                log.debug("KEY %s(%d) %s dropped: injector unavailable",
                          key_name(keycode), keycode, KEY_VALUE_NAMES[value])
        elif msg_type == TYPE_STATUS:
            self.status_frames += 1
            info = parse_status(payload)
            now = time.monotonic()
            if info is None:
                log.debug("STATUS with bad payload length %d", len(payload))
                return
            key = status_change_key(info)
            changed = key != self.last_status_key
            self.last_status = info
            self.last_status_key = key
            if (self.args.debug or changed or
                    now - self.last_status_log >= STATUS_LOG_INTERVAL):
                self.last_status_log = now
                log.info("STATUS proto=%d layout=%d layer=0x%02x keys_held=%d "
                         "uptime_ms=%d%s", info["proto"], info["layout"],
                         info["layer"], info["keys_held"], info["uptime_ms"],
                         " (changed)" if changed else "")
        elif msg_type == TYPE_HELLO:
            self.hello_frames += 1
            info = parse_hello(payload)
            self.last_hello = info
            if self.args.debug or info != getattr(self, "_hello_logged", None):
                self._hello_logged = info
                if info is None:
                    log.info("HELLO (bad payload length %d)", len(payload))
                else:
                    log.info("HELLO proto=%d fw=%d.%d layout=%d", info["proto"],
                             info["fw_major"], info["fw_minor"], info["layout"])
        elif msg_type == TYPE_TEXT:
            self.text_frames += 1
            log.info("TEXT %r", bytes(payload))
        else:
            self.parser.unknown_types += 1
            log.debug("unknown frame type 0x%02x payload=%s", msg_type,
                      payload.hex())

    # -- serial lifecycle --------------------------------------------------
    def open_serial(self):
        if serial is None:
            raise RuntimeError("pyserial is not installed "
                               "(python3 -c 'import serial')")
        return serial.Serial(
            port=self.args.port,
            baudrate=self.args.baud,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=self.args.read_timeout,
            xonxoff=False,
            rtscts=False,
            dsrdtr=False,
        )

    def run(self):
        log.info("receiver starting: port=%s baud=%d inject=%s stats=%ss",
                 self.args.port, self.args.baud, self.args.inject,
                 self.args.stats_interval)
        reconnect_errors = 0
        while not self.stop:
            if self.ser is None:
                try:
                    self.ser = self.open_serial()
                    log.info("serial: opened %s @ %d 8N1",
                             self.args.port, self.args.baud)
                    reconnect_errors = 0
                except (OSError, serial.SerialException) as exc:
                    reconnect_errors += 1
                    if reconnect_errors == 1 or reconnect_errors % 10 == 0:
                        log.warning("serial: cannot open %s: %s (retry #%d)",
                                    self.args.port, exc, reconnect_errors)
                    time.sleep(self.args.reconnect_delay)
                    self._log_stats()
                    continue

            try:
                data = self.ser.read(256)
            except (OSError, serial.SerialException) as exc:
                log.warning("serial: read failed: %s (reconnecting)", exc)
                self._release_all("serial error")
                self.close_serial()
                time.sleep(self.args.reconnect_delay)
                continue

            if data:
                self.bytes_in += len(data)
                for msg_type, payload in self.parser.feed(data):
                    self.handle_frame(msg_type, payload)
            self._log_stats()

        self.shutdown()

    def close_serial(self):
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
            # A new connection may start mid-frame; drop parser residue.
            self.parser.buf.clear()

    def _release_all(self, reason):
        """Release every injected held key so the host does not get stuck."""
        if not self.pressed:
            return
        log.warning("inject: releasing %d held key(s) (%s)",
                    len(self.pressed), reason)
        for keycode in sorted(self.pressed):
            self.injector.inject(keycode, KEY_RELEASE)
        self.pressed.clear()

    def shutdown(self):
        log.info("receiver stopping")
        self._release_all("shutdown")
        self._log_stats(force=True)
        self.close_serial()
        self.injector.close()
        log.info("final: bytes=%d frames[%s] key_events=%d injected=%d "
                 "hello=%d status=%d text=%d",
                 self.bytes_in, self.parser.stats(), self.key_events,
                 self.keys_injected, self.hello_frames, self.status_frames,
                 self.text_frames)

    def request_stop(self, signum, _frame):
        log.info("signal %d received, shutting down", signum)
        self.stop = True


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description="ADV -> CardputerZero Grove serial keyboard receiver "
                    "(PROTOCOL v1)")
    parser.add_argument("--port", default="/dev/ttyS0",
                        help="serial port (default: /dev/ttyS0)")
    parser.add_argument("--baud", type=int, default=115200,
                        help="baud rate (default: 115200)")
    parser.add_argument("--inject", default="/dev/cz_kbd_inject",
                        help="kernel injection misc device "
                             "(default: /dev/cz_kbd_inject)")
    parser.add_argument("--backend", choices=("auto", "misc", "uinput"),
                        default="auto",
                        help="injection backend: auto tries --inject then "
                             "falls back to uinput (default: auto)")
    parser.add_argument("--uinput", default="/dev/uinput",
                        help="uinput device for the fallback backend")
    parser.add_argument("--inject-retry", type=float, default=1.0,
                        help="seconds between injection open retries (1.0)")
    parser.add_argument("--reconnect-delay", type=float, default=1.0,
                        help="seconds between serial reopen attempts (1.0)")
    parser.add_argument("--read-timeout", type=float, default=0.2,
                        help="serial read timeout in seconds (0.2)")
    parser.add_argument("--stats-interval", type=float, default=30.0,
                        help="seconds between statistics lines (30)")
    parser.add_argument("--debug", action="store_true",
                        help="log every frame/key event and raw details")
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    logging.basicConfig(
        level=logging.DEBUG if args.debug else logging.INFO,
        format=">> %(asctime)s %(levelname)s %(message)s",
        datefmt="%H:%M:%S",
        stream=sys.stderr,
    )
    if serial is None:
        log.error("pyserial is required (apt install python3-serial)")
        return 2
    if not os.path.exists(args.port) and not args.port.startswith(("pty", "/dev/pts")):
        # /dev/ttyS0 may appear late (or the port may be a test pty); keep
        # trying rather than failing.
        log.warning("serial port %s does not exist yet, will retry", args.port)

    receiver = Receiver(args, make_injector(args))
    signal.signal(signal.SIGINT, receiver.request_stop)
    signal.signal(signal.SIGTERM, receiver.request_stop)
    receiver.run()
    return 0


if __name__ == "__main__":
    sys.exit(main())

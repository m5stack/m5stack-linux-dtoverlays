# ADV → CardputerZero Grove serial keyboard protocol

This document specifies the wire protocol used by the Cardputer-ADV keyboard
firmware and the CardputerZero receiver in this directory
([`cz_serial_kbd.py`](cz_serial_kbd.py)). It describes the current firmware
**v2.1** behavior: v1 keyboard frames are unchanged, and v2 adds a reverse
channel with command and serial-OTA frame types. For deployment notes, wiring,
and service usage see [`README.md`](README.md).

## 1. Topology and physical layer

```
M5Stack Cardputer-ADV (ESP32-S3)                M5Stack CardputerZero (Linux, CM0)
  TCA8418 keypad + Fn/Sym/Shift layers            /dev/ttyS0 (Grove UART, G14/G15)
  -> v1 frame builder  ── Grove UART 115200 ──▶   cz_serial_kbd.py
                                                    -> /dev/cz_kbd_inject (misc char dev)
                                                    -> TCA8418 input_dev -> evdev -> APPLaunch
```

### Wiring (3.3 V TTL, minimum 3 wires)

| ADV Grove | Signal (firmware v2.1 role) | Direction | CZ Grove JP4 | Notes |
| --- | --- | --- | --- | --- |
| Black | GND | — | pin 1 GND | **Required**: both sides must share ground. |
| White | GPIO1 = TX | ADV → CZ | pin 4 = G15 UART RXD | Keyboard data (v1) and v2 responses. |
| Yellow | GPIO2 = RX | CZ → ADV | pin 3 = G14 UART TXD | Reverse channel (v2 commands / OTA). Not used by the keyboard receiver. |
| Red | +5 V | — | pin 2 = GROVE_5V | **Do not connect.** CZ's Grove 5 V rail is output-only; back-feeding it can disable the Grove signal path. Do not power the ADV from CZ Grove. |

A standard Grove cable is 1:1 same-color through, which matches the firmware
default (TX on white/GPIO1, RX on yellow/GPIO2). If the measured CZ pins differ,
change the wiring only; the protocol does not depend on pin numbers.

| Parameter | Value |
| --- | --- |
| Baud rate / framing | **115200, 8N1**, no flow control, LSB first |
| Logic level | **3.3 V TTL only** (never RS-232 levels) |
| CardputerZero port | `/dev/ttyS0` (Grove UART, G14 TXD / G15 RXD) |
| Grove mode | `GROVE_SW` (GPIO4) low = UART; default on CardputerZero |
| Direction (v1) | One-way ADV → CZ, no ACK, no retransmission; receiver resynchronizes on header + CRC |
| Direction (v2) | Bidirectional on the same link; v1 frames unchanged |

The CZ UART is a mini UART: keep 115200 (do not raise to 921600).
`serial-getty@ttyS0` is inactive/disabled on the CardputerZero image, and the
kernel console stays on `tty1`. If Bluetooth (`hci_uart_bcm serial0-0`) ever
claims the UART, confirm ttyS0 ownership before changing the protocol
implementation; the frame format is unaffected.

## 2. Frame format

```
+------+------+------+------+------------------+------+
| 0xA5 | 0x5A | LEN  | TYPE |  PAYLOAD[LEN]    | CRC8 |
+------+------+------+------+------------------+------+
```

| Field | Size | Meaning |
| --- | --- | --- |
| `SYNC0` | 1 B | `0xA5` |
| `SYNC1` | 1 B | `0x5A` |
| `LEN` | 1 B | Payload length. v1 message types: **1..48**. |
| `TYPE` | 1 B | Message type (section 3, section 6). |
| `PAYLOAD` | `LEN` B | Type-specific payload. |
| `CRC8` | 1 B | CRC-8 over `LEN, TYPE, PAYLOAD` (excluding the two sync bytes). |

- **CRC-8**: polynomial **0x07**, init **0x00**, no reflection, xorout **0x00**
  (same algorithm as M5IO-HUB). Reference implementation:

  ```python
  crc = 0x00
  for byte in (len_byte, type_byte, *payload):
      crc ^= byte
      for _ in range(8):
          if crc & 0x80:
              crc = ((crc << 1) ^ 0x07) & 0xFF
          else:
              crc = (crc << 1) & 0xFF
  ```

- All multi-byte integers are **little-endian (LE)**.
- **Resynchronization requirement**: the receiver must tolerate arbitrary
  garbage bytes. It slides a window looking for `A5 5A`; if `LEN` is out of
  range or the CRC does not match, it drops exactly **one** byte and searches
  again. An embedded `A5 5A` inside a payload therefore cannot wedge the
  parser permanently; the worst case degrades to byte-by-byte resync.
- The receiver parser in [`cz_serial_kbd.py`](cz_serial_kbd.py) accepts
  `LEN` in `1..48` (the v1 range). Frames with a larger `LEN` are counted as
  length errors and dropped. Unknown `TYPE` values are counted and ignored.

## 3. v1 message types

### 0x01 — KEY_EVENT (primary)

```
payload = keycode: u16 LE | value: u8          (LEN = 3)
value   = 0 release | 1 press | 2 autorepeat
```

- `keycode` is a Linux `input-event-codes.h` `KEY_*` code, the same source the
  CZ on-board TCA8418 driver emits.
- Modifiers are ordinary key events (`KEY_LEFTCTRL`=29, `KEY_LEFTSHIFT`=42,
  `KEY_LEFTALT`=56, `KEY_LEFTMETA`=125, ...). The receiver injects them as-is;
  the host derives modifier state from them.
- Consumer keys use Linux `KEY_*` codes as well: `KEY_PLAYPAUSE`=164,
  `KEY_NEXTSONG`=163, `KEY_PREVIOUSSONG`=165, `KEY_MUTE`=113, `KEY_VOLUMEUP`=115,
  `KEY_VOLUMEDOWN`=114, `KEY_BRIGHTNESSDOWN`=224, `KEY_BRIGHTNESSUP`=225.
- **Fn/Sym/Shift layers are resolved on the ADV** before sending. The ADV
  keymap stores Linux keycodes for each layer (base/shift/sym/fn), so the
  emitted keycode is the final keycode, matching the CZ built-in keymap
  semantics (`linux,keymap` / `linux,keymap1` / `linux,keymap2` in the
  CardputerZero overlays) for the selected layout.
- Each key state change is sent immediately (the TCA8418 is polled every
  ~4 ms; one frame per event).
- The receiver injects `[u16 LE keycode][u8 value]` through
  `/dev/cz_kbd_inject`. The driver validates `1 <= keycode <= KEY_MAX` and
  `value <= 2` and ignores invalid records. The receiver tracks held keys and
  sends releases for them on shutdown or serial error (see section 7).

### 0x02 — STATUS

```
payload = proto_ver: u8 (=1) | layout: u8 | layer: u8 | keys_held: u8 | uptime_ms: u32 LE
LEN     = 8
```

- `layout`: `0` = cz (CardputerZero-projected keymap), `1` = adv (native ADV
  keymap). The current layout is reported so the host can show it.
- `layer`: bit 0 = Fn, bit 1 = Sym, bit 2 = Shift (`0` = base layer).
- `keys_held`: number of keys the ADV currently considers pressed.
- `uptime_ms`: free-running ADV uptime in milliseconds.
- Sent once per second as a heartbeat / self-check. The receiver may ignore the
  content and use it only for liveness; it logs the frame on real state changes
  (`proto_ver/layout/layer/keys_held`) or at most every 60 s. `uptime_ms`
  changes on every heartbeat and is therefore **excluded from change
  detection** (full details are logged on every frame with `--debug`).

### 0x03 — HELLO

```
payload = proto_ver: u8 (=1) | fw_major: u8 | fw_minor: u8 | layout: u8
LEN     = 4
```

- Sent immediately after ADV power-on/reset and repeated every 5 s. No ACK is
  required.
- Current firmware **v2.1** reports `proto_ver=1`, `fw_major=2`, `fw_minor=1`
  (HELLO keeps the v1 format; only the version numbers changed).
- The receiver logs the first HELLO and any changed HELLO.

### 0x04 — TEXT (debug/demo, optional)

```
payload = ASCII text (<= 32 bytes)             (LEN = 1..32)
```

- Used for injection tests such as `type <text>`. The receiver logs the bytes
  only; v1 does not require text rendering or per-character injection.
- `0x00` and `0x7F` are reserved. Unknown types are ignored by the receiver.
- Future extensions add a new `TYPE` or raise `proto_ver` in HELLO/STATUS.

## 4. Example frames (CRC included)

All bytes are hexadecimal.

| Meaning | Wire bytes |
| --- | --- |
| KEY_A press (`keycode=30`) | `A5 5A 03 01 1E 00 01 39` |
| KEY_A release | `A5 5A 03 01 1E 00 00 3E` |
| KEY_A repeat | `A5 5A 03 01 1E 00 02 30` |
| KEY_LEFTSHIFT press (`keycode=42`) | `A5 5A 03 01 2A 00 01 73` |
| KEY_PLAYPAUSE press (`keycode=164`) | `A5 5A 03 01 A4 00 01 54` |
| HELLO proto=1, fw=0.1, layout=cz (early v1 example) | `A5 5A 04 03 01 00 01 00 01` |
| HELLO proto=1, fw=2.1, layout=cz (current firmware) | `A5 5A 04 03 01 02 01 00 D7` |
| HELLO proto=1, fw=2.1, layout=adv (current firmware) | `A5 5A 04 03 01 02 01 01 D0` |
| STATUS proto=1, layout=cz, layer=base, held=0, uptime=0 | `A5 5A 08 02 01 00 00 00 00 00 00 00 A8` |
| STATUS proto=1, layout=cz, layer=base, held=0, uptime=1000 ms | `A5 5A 08 02 01 00 00 00 E8 03 00 00 C1` |
| TEXT `hello` | `A5 5A 05 04 68 65 6C 6C 6F 9C` |

CRC self-check vectors (poly 0x07 / init 0x00):

| Input bytes (LEN, TYPE, PAYLOAD) | CRC8 |
| --- | --- |
| `03 01 1E 00 01` | `0x39` |
| `03 01 1E 00 00` | `0x3E` |

`tools/selftest_proto.py` checks these vectors and example frames byte-for-byte.

## 5. Keycode semantics

- Every transmitted keycode is a Linux `KEY_*` code. The ADV keymap tables
  store Linux keycodes directly, which keeps ADV output and the CZ built-in
  TCA8418 keymap (`linux,keymap` / `linux,keymap1` / `linux,keymap2` in the
  CardputerZero overlays and `tca8418_keypad_m5stack_keymap.map`) semantically
  aligned.
- `layout=cz` selects the keymap projected onto the CardputerZero physical
  layout (4×11 main block plus the two top-right keys). `layout=adv` selects
  the native Cardputer-ADV layout. The keymap is selected on the ADV; the
  receiver only sees final keycodes.
- Modifier state is not sent as a separate field: `KEY_LEFTSHIFT` etc. are
  ordinary press/release events, so chords work naturally through the kernel
  input stack.
- A `value=2` autorepeat frame is forwarded as `EV_KEY` value 2. The value is
  defined by the protocol and passed through as-is, but current firmware v2.1
  sends only press/release events on key state changes (no autorepeat), and
  the CardputerZero overlays do not set `keypad,autorepeat`.

## 6. v2 extensions (current firmware v2.1)

Firmware v2 keeps all v1 ADV → CZ frames and the v1 frame format unchanged;
HELLO still uses the v1 layout with `fw_major=2`, `fw_minor=1`. The v2
additions let the host query the ADV and update its firmware over the same
Grove UART when USB is disconnected.

- `LEN` may be **0..250** for v2 frame types (`OTA_DATA` uses up to 250);
  v1 types remain `LEN <= 48`.
- `OTA_END` has `LEN=0`; all other v2 payloads below are non-empty.

### CZ → ADV

| TYPE | Name | PAYLOAD |
| --- | --- | --- |
| `0x21` | PING | `nonce: u32` |
| `0x22` | CMD | `cmd: u8` (+ `arg: u8` for `SET_LAYOUT`) — `0x01`=STATUS, `0x02`=SET_LAYOUT (`0`=cz, `1`=adv), `0x03`=REBOOT, `0x04`=RESET_KEYMAP, `0x05`=FW_INFO |
| `0x23` | OTA_BEGIN | `total: u32 LE \| sha256[32] \| chunk: u16 LE \| flags: u8` (39 B) |
| `0x24` | OTA_DATA | `seq: u16 LE \| data[chunk]` (`LEN = 2 + chunk`, chunk 1..240) |
| `0x25` | OTA_END | empty (`LEN = 0`) |
| `0x26` | OTA_ABORT | `reason: u8` (`1`=user, `2`=timeout, `3`=protocol, `4`=sha256) |

### ADV → CZ

| TYPE | Name | PAYLOAD |
| --- | --- | --- |
| `0x28` | ACK | `next_seq: u16 LE \| status: u8` (`0`=ok, `1`=seq/CRC error retry, `2`=flash error) |
| `0x29` | OTA_STATE | `state: u8 \| received: u32 LE \| error: u8` (`state`: 0 idle, 1 ready, 2 receiving, 3 verifying, 4 done, 5 error; `error`: 0 none, 1 param, 2 ota_begin, 3 flash write, 4 sha256, 5 seq) |
| `0x2A` | CMD_RESP | `cmd: u8 \| status: u8 \| data…` (data is ASCII or binary per command) |
| `0x2B` | SYS_INFO | `fw: u16 LE \| reset_reason: u8 \| boot_count: u16 LE \| partition: u8 \| free_heap: u32 LE` |

- `fw` encodes major/minor as `major << 8 | minor` (for v2.1: `0x0201`).
  `partition`: `0`=ota_0, `1`=ota_1, `2`=factory. `reset_reason` uses the
  ESP-IDF `esp_reset_reason_t` enum (e.g. `3`=SW, `11`=USB).
- PING is answered with `CMD_RESP cmd=0`; CMD STATUS with `CMD_RESP cmd=1`
  and UTF-8 status text; CMD FW_INFO with `SYS_INFO`. During OTA the ADV
  pauses STATUS/HELLO heartbeats.
- **The keyboard receiver in this directory is a v1 consumer.** It does not
  send v2 frames and has no OTA/command logic. It ignores v2 ADV → CZ frame
  types (`0x28`..`0x2B`) as unknown when they fit its v1 parser, and rejects
  `LEN > 48`. A v2 OTA/command host tool must own `/dev/ttyS0` with
  `cz-kbd-serial.service` stopped; the daemon would otherwise consume the
  shared serial stream.

## 7. Receiver requirements

A conforming v1 receiver (implemented by `cz_serial_kbd.py`):

1. Opens the serial port at 115200 8N1 with no flow control and tolerates the
   port appearing late or disappearing: reopen/retry instead of exiting.
2. Parses frames with the sliding-window resync rules in section 2, including
   frames split across reads, arbitrary garbage, invalid `LEN`, and CRC errors.
   Tracks counters for good frames, CRC errors, length errors, resyncs,
   dropped bytes, and unknown types.
3. For KEY_EVENT, injects `keycode`/`value` into the same `input_dev` as the
   on-board keypad through `/dev/cz_kbd_inject` (preferred; ABI in
   [`README.md`](README.md)) or falls back to a `/dev/uinput` virtual keyboard
   when the misc device is unavailable. Invalid/malformed KEY_EVENT frames
   (wrong length or `value > 2`) are ignored.
4. Retries injection open/write failures with a backoff instead of exiting, and
   tracks keys held by injection. On shutdown (SIGINT/SIGTERM), serial read
   error, or reconnect, it sends releases for all keys it still holds so the
   host does not keep a stuck key.
5. Logs HELLO changes, STATUS state changes (ignoring `uptime_ms`; unchanged
   STATUS at most every 60 s), and TEXT; counts and ignores unknown types.
   `--debug` logs every frame with raw payload details.
6. Provides periodic statistics (frame counters, injection counters).

## 8. Compatibility notes and pitfalls

- Grove is **3.3 V TTL**. Never connect RS-232 levels or the 5 V rail between
  the two boards; always connect GND.
- CardputerZero's Grove 5 V output (`grove_5v_out`) is off by default and must
  stay off for this link. `GROVE_SW` (GPIO4) must stay low (UART mode).
- `/dev/uinput` is normally root-only (0600). The uinput fallback therefore
  needs extra permissions, and APPLaunch opens the built-in keyboard node by
  default, so plain uinput events are not seen by the launcher without
  changing `LV_LINUX_KEYBOARD_DEVICE` (see the drop-in in this directory).
- v1 has no ACK/retransmission. A lost KEY_EVENT release is not recovered until
  the receiver releases held keys on shutdown/serial error or a new press/
  release arrives; wire quality and a short Grove cable matter. CRC errors are
  dropped and never injected as keys.
- When firmware v2.1 is running, use a v2 host tool for commands/OTA and stop
  `cz-kbd-serial.service` while it owns the port; restart the service afterward.
- The protocol version reported in HELLO/STATUS (`proto_ver=1`) refers to the
  frame format; the firmware version (`fw_major=2`, `fw_minor=1`) is separate.

# CardputerZero Grove serial keyboard receiver (`kbd-serial`)

Userspace half of the Cardputer-ADV → CardputerZero (CZ) Grove UART keyboard
forwarding feature. The ADV sends its TCA8418 key events as small framed
messages over the Grove UART; this receiver parses them and injects the Linux
`KEY_*` events into the CZ on-board TCA8418 keypad input device, so APPLaunch
and any other application see remote keys exactly like locally typed ones.

This directory lives under `scripts/kbd-serial/`. The kernel/overlay/udev side
is in `modules/tca8418-1.0/` and the CardputerZero overlays under
`modules/CardputerZero/`. The driver only enables the injection endpoint when
the keypad DT node carries the opt-in property `m5stack,kbd-inject` (disabled
by default; see [Device-tree property and overlay](#device-tree-property-and-overlay)).

This repository does **not** provide build or install integration for
`scripts/kbd-serial/`; deploy the receiver and reference unit/drop-in files
yourself as described under [Deployment](#deployment), or use your own
packaging.

- Wire protocol: [`PROTOCOL.md`](PROTOCOL.md) (v1 frames, current firmware v2.1
  extensions, CRC vectors, example frames).

## Architecture and data flow

```
Cardputer-ADV (ESP32-S3)                       CardputerZero (Linux, CM0)
┌──────────────────────────────┐              ┌─────────────────────────────────────────────┐
│ TCA8418 keypad               │              │  /dev/ttyS0  (Grove UART, G15 RXD / G14 TXD)│
│  -> Fn/Sym/Shift keymap      │              │      │                                      │
│  -> PROTOCOL v1 frame builder│  Grove UART  │      ▼                                      │
│     (KEY_EVENT/STATUS/HELLO) │ 115200 8N1   │  cz-kbd-serial.service                      │
│                              ├─────────────▶│  └─ cz_serial_kbd.py (FrameParser)          │
│                              │  3.3V TTL    │       ├─ KEY_EVENT -> /dev/cz_kbd_inject    │
│                              │              │       │     (misc char dev, mode 0660)      │
│                              │              │       │     -> tca8418 input_dev           │
│                              │              │       │     -> evdev -> APPLaunch / apps   │
│                              │              │       └─ STATUS/HELLO/TEXT -> journal log  │
└──────────────────────────────┘              └─────────────────────────────────────────────┘
```

- `KEY_EVENT` values are Linux `KEY_*` keycodes; modifier keys are ordinary
  key events. Fn/Sym/Shift layers are resolved on the ADV, so the receiver
  forwards the final keycode.
- Injection into the *same* `input_dev` as the physical keyboard is what makes
  APPLaunch work without changing the launcher itself.
- `STATUS` (1 Hz) and `HELLO` (boot + every 5 s) are mostly diagnostic; the
  receiver logs real state changes and periodic stats.
- v2 (firmware 2.1) adds a reverse channel for commands and serial OTA on the
  same wires. This daemon is a v1 keyboard consumer only; see
  [PROTOCOL.md](PROTOCOL.md) section 6 and "Known limitations".

## Wiring

Minimum 3 wires (3.3 V TTL, 115200 8N1, no flow control). The Grove cable is
1:1 same-color through, which matches firmware v2.1's default pin roles.

| ADV Grove | ADV signal | Direction | CZ Grove JP4 | CZ signal | Notes |
| --- | --- | --- | --- | --- | --- |
| Black | GND | — | pin 1 | GND | **Required** common ground. |
| White | GPIO1 = TX | ADV → CZ | pin 4 | G15 = UART RXD | Keyboard data (and v2 responses). |
| Yellow | GPIO2 = RX | CZ → ADV | pin 3 | G14 = UART TXD | Reverse channel for v2 commands/OTA; optional for v1 keyboard use. |
| Red | +5 V | — | pin 2 | GROVE_5V (output only) | **Do not connect.** Back-feeding CZ Grove 5 V can disable the Grove signal path; do not power the ADV from CZ Grove. |

- CZ serial device: `/dev/ttyS0`; Grove UART mode requires `GROVE_SW` (GPIO4)
  low, which is the default (`grove_fun` brightness `0`). Do not enable
  `serial-getty@ttyS0` and keep `console=tty1`; the port is dedicated to this
  link.
- The CZ UART is a mini UART: keep **115200** baud (do not use 921600).
- Never connect RS-232 levels or 5 V logic. Check that nothing else (for
  example `hci_uart_bcm` Bluetooth) claims `serial0-0`/`ttyS0`.

## Driver side: DT property, `/dev/cz_kbd_inject`, udev

### Device-tree property and overlay

The TCA8418 driver in `modules/tca8418-1.0/tca8418_keypad_m5stack.c` enables
remote injection only when the keypad node has the boolean property
`m5stack,kbd-inject`:

```dts
tca8418@34 {
        compatible = "m5stack,tca8418c";
        ...
        m5stack,kbd-inject;
};
```

The property is **not set by default** in the shipped overlays:

- `modules/CardputerZero/cardputerzero-v3-overlay.dts`
- `modules/CardputerZero/cardputerzero-v5-overlay.dts`
- `modules/tca8418-1.0/tca8418_m5stack.dts`

It is also not set in `modules/CardputerQ/cardputerq-overlay.dts`. A board
integrator must add `m5stack,kbd-inject;` to the `tca8418@34` node of the board
overlay to opt in, then rebuild/reinstall the driver and overlay. Without the
property, the driver behavior is unchanged: no `/dev/cz_kbd_inject` is created
and the keybits/udev classification stay as on the stock driver (Cardputer.Q is
unaffected).

When the property is present, the driver:

1. expands the on-board keypad `input_dev` keybits to cover Linux `KEY_*`
   1..255 before registering it, so injected modifiers, function keys, and
   consumer keys are accepted;
2. registers a misc character device named `cz_kbd_inject` after
   `input_register_device()` succeeds (registration failure is non-fatal and
   logs a warning).

### `/dev/cz_kbd_inject` ABI

| Item | Definition |
| --- | --- |
| Node | `/dev/cz_kbd_inject` (misc device, `.mode = 0660`) |
| Group | `input` (set by the udev rule below, together with `MODE="0660"`) |
| Fops | `.write` only |
| Record format | `[keycode: u16 LE][value: u8]`, **3 bytes per record** |
| Values | `0` = release, `1` = press, `2` = autorepeat |
| Validation | `1 <= keycode <= KEY_MAX`, `value <= 2`; invalid records are skipped |
| Synchronization | `input_event(input, EV_KEY, keycode, value)` on the same `input_dev` as the on-board keypad; one `input_sync()` at the end of a write if at least one valid record was reported |
| Errors | `-EINVAL` for zero length or length not a multiple of 3; `-ENODEV` when the input device is not ready / torn down; `-EFAULT` on a bad user buffer (already-reported records are flushed first) |

`cz_serial_kbd.py` writes one 3-byte record per KEY_EVENT (so each key event is
one write and one sync). The fallback `--backend uinput` path does not use this
device.

`input_event()` silently ignores keycodes that are not present in the input
device's keybit. With `m5stack,kbd-inject` the driver advertises Linux `KEY_*`
1..255 plus `KEY_CD`/`KEY_DVD`, which covers every keycode the current ADV
keymaps emit; a different keycode range would also need to be added to the
keybit.

### udev aliases and APPLaunch compatibility

The rules live in `modules/tca8418-1.0/99-cardputer-keyboard.rules` and are
installed to `/etc/udev/rules.d/99-cardputer-keyboard.rules` by the TCA8418
module install (for example `make -C modules/CardputerZero install`, which
pulls it in through `modules/tca8418-1.0`). They provide:

- `/dev/input/cardputer-zero-internal` — stable alias for the built-in keyboard
  evdev node (existing rule, `GROUP="input"`, `MODE="0660"`);
- `/dev/input/by-path/platform-3f804000.i2c-event` — backward-compatible
  un-suffixed by-path alias. When a board enables `m5stack,kbd-inject`,
  advertising `KEY_*` 1..255 makes udev's `input_id` classify the node as
  `kbd`, so `60-persistent-input.rules` emits only
  `platform-3f804000.i2c-event-kbd`; APPLaunch opens the un-suffixed name by
  hardcoded path and would otherwise log `Invalid path ...` and lose the
  keyboard;
- `/dev/cz_kbd_inject` — `GROUP="input"`, `MODE="0660"`.

When `m5stack,kbd-inject` is not enabled, the extra by-path alias and misc rule
are harmless no-ops.

On top of the udev rule, [`APPLaunch-keyboard.conf`](APPLaunch-keyboard.conf)
is a **reference** systemd user drop-in for
`/etc/systemd/user/APPLaunch.service.d/keyboard.conf` (this repository does not
install it). It sets
`LV_LINUX_KEYBOARD_DEVICE=/dev/input/cardputer-zero-internal` and waits (up to
30 s) for that node before APPLaunch starts, as a second line of defense.

After changing the driver, overlays, or udev rules:

- stop `cz-kbd-serial.service` before reloading the module (an open
  `/dev/cz_kbd_inject` fd pins the module);
- reload udev (`sudo udevadm control --reload`) or reboot so the new rules take
  effect;
- restart the APPLaunch user service (or reboot) so it reopens the recreated
  evdev node; if `systemctl --user` is not reachable over SSH, reboot or use
  the desktop session.

## Deployment

This repository does **not** build or install `scripts/kbd-serial/`; the files
here are the source/reference copies. Copy and deploy them yourself (or use
your own packaging).

### Dependencies

On the CardputerZero image:

- Python 3 and **pyserial** (`python3-serial`):

  ```sh
  sudo apt-get update
  sudo apt-get install -y python3-serial
  ```

- The reference service runs as `User=pi`. `pi` must be in the `input` (for
  `/dev/cz_kbd_inject` and the keyboard evdev) and `dialout` (for `/dev/ttyS0`)
  groups:

  ```sh
  id pi                               # expect input and dialout
  sudo usermod -aG input,dialout pi   # only if missing; re-login or reboot
  ```

- The TCA8418 driver and board overlay must be built/installed with
  `m5stack,kbd-inject` enabled (and the udev rules from `modules/tca8418-1.0/`
  loaded) so that `/dev/cz_kbd_inject` exists. Kernel headers matching the
  running kernel are needed only to rebuild the TCA8418 module and overlays;
  see the top-level README and
  `modules/CardputerZero/Makefile`.

### Reference files (copy manually)

| Source (in `scripts/kbd-serial/`) | Suggested target | Mode | Notes |
| --- | --- | --- | --- |
| `cz_serial_kbd.py` | `/usr/local/bin/cz_serial_kbd.py` | `0755` | Receiver daemon; path used by the reference unit. |
| `cz-kbd-serial.service` | `/etc/systemd/system/cz-kbd-serial.service` | `0644` | Reference systemd unit; adjust `User=`/paths if needed. |
| `APPLaunch-keyboard.conf` | `/etc/systemd/user/APPLaunch.service.d/keyboard.conf` | `0644` | Reference user drop-in for APPLaunch's keyboard node; optional. |

These paths are the defaults expected by the reference unit and drop-in; if you
install elsewhere, update the unit/commands accordingly. Reload systemd/udev (or
reboot) after copying the files.

Reverting the kernel/driver/overlay side is separate: if you added
`m5stack,kbd-inject` to an overlay, remove it, rebuild/reinstall the stock
TCA8418 module and overlays (`modules/tca8418-1.0/`), and restart APPLaunch.
The by-path alias rule in `99-cardputer-keyboard.rules` is harmless with the
stock driver, but remember to stop the daemon before module unload/reload.

## Testing and debugging

### Service status and logs (reference unit)

```sh
systemctl status cz-kbd-serial.service
journalctl -u cz-kbd-serial -f
```

Expected healthy output when the ADV is connected and sending:

```text
receiver starting: port=/dev/ttyS0 baud=115200 inject=/dev/cz_kbd_inject stats=60.0s
serial: opened /dev/ttyS0 @ 115200 8N1
inject: opened /dev/cz_kbd_inject
HELLO proto=1 fw=2.1 layout=0
KEY KEY_A(30) press
KEY KEY_A(30) release
stats: bytes=... frames[good=... crc_err=0 len_err=0 resync=0 dropped=0 unknown=0] keys_injected=... held=0
stats: misc path=/dev/cz_kbd_inject open=True open_err=0 write_err=0 dropped=0
```

Notes on logging:

- Each key press/release logs one `KEY ...` line; repeat frames are logged only
  with `--debug`.
- `STATUS` is logged on real state changes (`proto/layout/layer/keys_held`),
  at most every 60 s when unchanged, and on every frame with `--debug`.
  `uptime_ms` alone is not treated as a change, so the 1 Hz heartbeat does not
  flood the journal.
- Use `journalctl -u cz-kbd-serial --since "5 min ago"` or add `--debug`
  temporarily (for example via a systemd drop-in or by running the daemon
  manually) when diagnosing CRC/resync issues.

### Host-side self-test (no hardware needed)

Run from this directory (`scripts/kbd-serial/`):

```sh
python3 tools/selftest_proto.py
```

This checks the PROTOCOL.md CRC and example-frame vectors, frame parser resync
behavior, STATUS log-noise behavior, the 3-byte inject record ABI, held-key
release on shutdown, and (when pyserial is installed) runs a pty end-to-end
smoke test of the daemon. Use `--no-pty` to skip the pty part.

### Manual frame injection

[`tools/send_proto.py`](tools/send_proto.py) builds and sends protocol frames
using the daemon's own protocol implementation. It needs pyserial. Run it from
this directory (`scripts/kbd-serial/`), or prefix the command with
`scripts/kbd-serial/` from the repository root.

```sh
# Check the full RX -> parse -> inject path with the service running.
# Only do this on /dev/ttyS0 while the ADV is disconnected/idle: two
# transmitters on the same UART would collide.
sudo python3 tools/send_proto.py --port /dev/ttyS0 key 30 1   # KEY_A press
sudo python3 tools/send_proto.py --port /dev/ttyS0 key 30 0   # KEY_A release
sudo python3 tools/send_proto.py --port /dev/ttyS0 chord      # Shift+A demo
sudo python3 tools/send_proto.py --port /dev/ttyS0 hello      # HELLO v2.1
sudo python3 tools/send_proto.py --port /dev/ttyS0 status
sudo python3 tools/send_proto.py --port /dev/ttyS0 seq        # A, Shift+A, PLAYPAUSE, RIGHT
sudo python3 tools/send_proto.py --port /dev/ttyS0 raw "a5 5a 03 01 1e 00 01 39"

# Or use a pty pair as fake serial (no ADV and no real ttyS0 needed):
#   socat -d -d pty,raw,echo=0 pty,raw,echo=0
# then start the daemon on one end and send_proto.py on the other.
```

`send_proto.py` does not open `/dev/cz_kbd_inject`; keep the daemon running to
observe the injection. Watch `journalctl -u cz-kbd-serial -f` while sending.

Useful device checks:

```sh
ls -l /dev/cz_kbd_inject /dev/ttyS0
ls -l /dev/input/cardputer-zero-internal \
      /dev/input/by-path/platform-3f804000.i2c-event
readlink -f /dev/input/cardputer-zero-internal
```

### uinput fallback

`--backend auto` (the default) prefers `/dev/cz_kbd_inject` if it exists at
startup, otherwise falls back to `--backend uinput` (`/dev/uinput`). The
fallback creates a userspace virtual keyboard via raw ioctl (no python-evdev
needed) and releases held keys on exit. It is useful for bring-up without the
patched driver, but:

- `/dev/uinput` is normally root-only (`0600`), so the fallback needs extra
  permissions or running as root;
- APPLaunch does not open the virtual device by default (it opens
  `/dev/input/cardputer-zero-internal` / the by-path alias). Plain uinput events
  only reach APPLaunch if `LV_LINUX_KEYBOARD_DEVICE` is pointed at the uinput
  node, which is not what the shipped drop-in does.

## Known limitations

- **Injection is opt-in and off by default.** The shipped CardputerZero and
  Cardputer.Q overlays do not set `m5stack,kbd-inject`, so `/dev/cz_kbd_inject`
  does not exist and remote keys are not injected until a board overlay enables
  the property and the driver/overlay are rebuilt/reinstalled.
- **v1 is one-way, no ACK/retransmission.** Lost bytes are dropped via CRC
  checks and the parser resynchronizes; bad frames never inject keys. A lost
  release frame can leave a key held on the host until the daemon releases held
  keys on shutdown/serial error or another event arrives.
- **Autorepeat:** current firmware v2.1 emits press/release on state changes
  and does not generate repeat events; the CardputerZero overlays do not set
  `keypad,autorepeat`, so holding a key does not generate repeats today.
  `value=2` repeat frames are part of the protocol and are forwarded as-is if
  a future firmware build sends them.
- **uinput fallback** is not visible to APPLaunch by default and requires
  `/dev/uinput` permissions; the kernel injection path is the supported one.
- **v2 commands and OTA** are not implemented by this daemon. A v2 host tool
  must stop `cz-kbd-serial.service` to own `/dev/ttyS0` and restart it
  afterward; otherwise the daemon consumes the shared stream.
- **`--backend auto` is decided at startup.** The systemd unit waits for
  `/dev/cz_kbd_inject` (ExecStartPre) and the daemon retries injection opens
  forever, but if the misc node appears only after the daemon has already
  fallen back to uinput, restart the service.
- **udev/APPLaunch compatibility is image-sensitive.** Re-check the aliases
  after a system/image upgrade or after changing the keyboard driver; the
  by-path name can change when the driver's keybits change.
- **Kernel upgrades** require rebuilding/reinstalling the TCA8418 module for
  the new kernel; the userspace daemon itself is kernel-version independent.
- The ADV `layout=cz` mapping is projected onto the CZ physical layout and may
  not match ADV key legends; `layout=adv` selects the native ADV layout (see
  PROTOCOL.md).
- Cardputer-ADV firmware is a separate project and is not built from this
  repository.

## See also

- [`PROTOCOL.md`](PROTOCOL.md) — wire protocol, v1 messages, v2 extensions,
  example frames, compatibility notes.
- `modules/tca8418-1.0/` — TCA8418 driver, keymap, udev rules, and the opt-in
  injection endpoint.
- `modules/CardputerZero/` — CardputerZero board overlays and Makefile.
- Top-level [`README.md`](../../README.md) — repository overview.

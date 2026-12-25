# m5stack-linux-dtoverlays

Linux board support for M5Stack Linux devices: device-tree overlays,
out-of-tree kernel drivers, udev/systemd integration, reference boot
configuration, userspace tools, examples, and documentation.

## Supported products

| Product | Hardware | Where to start |
| --- | --- | --- |
| **CM4Stack** | Raspberry Pi CM4 (BCM2711) | [overlays/cm4stack/README.md](overlays/cm4stack/README.md), `modules/m5stack-cm4/`, `modules/aw882xx/` |
| **Cardputer Zero** | Raspberry Pi CM0 (v3/V0.3 and v5/V0.5 revisions) | `modules/CardputerZero/` and the peripheral modules below |
| **Cardputer.Q** | Arduino UNO Q (QRB2210 / qcm2290 + PM4125) carrier board with M5IO-HUB | [modules/CardputerQ/README.md](modules/CardputerQ/README.md), [modules/CardputerQ/audio/README.md](modules/CardputerQ/audio/README.md) |

Product documentation for CoreMP135 and UnitV3 is available under
[`doc/`](doc/README.md).

## Repository layout

| Path | Contents |
| --- | --- |
| `overlays/` | Prebuilt CM4Stack overlays and boot reference files |
| `modules/` | Board support, out-of-tree drivers, overlays, audio stack, and tools |
| `firmware/` | Reference boot configuration and prebuilt overlays |
| `doc/` | Product documentation (mostly Chinese); start at [doc/README.md](doc/README.md) |
| `examples/` | Linux examples (LVGL, M5GFX/LGFX, Qt) |
| `scripts/` | Cardputer.Q device helpers and the Cardputer Zero Grove serial keyboard receiver |
| `tools/` | Standalone utilities (for example `pi-config` for Raspberry Pi) |
| `update/` | CoreMP135 update metadata |

`firmware/Cm4Stack/` mirrors the CM4Stack files in `overlays/cm4stack/`, while
`firmware/CardputerZero/` contains legacy reference files: build the current
Cardputer Zero v3/v5 overlays from `modules/CardputerZero/`.

## Prerequisites

- `make`, `cpp`, `dtc`, and `git`.
- For module builds: a configured Linux kernel tree/headers. Pass
  `KERNELDIR=/path/to/linux` (and, for modules that support it,
  `KERNEL_OUT=/path/to/output` when the build output is separate). On a
  device, `KERNELDIR` defaults to the running kernel's headers.
- For cross builds from an x86 host: `ARCH=arm64` and
  `CROSS_COMPILE=aarch64-linux-gnu-`, where supported by the module Makefile.
- Python 3 for the userspace tools.

Clone the repository and initialize the example submodules:

```sh
git clone --recurse-submodules https://github.com/m5stack/m5stack-linux-dtoverlays
cd m5stack-linux-dtoverlays
```

## Quick start

The top-level Makefile is a thin wrapper for CM4Stack and currently only
provides the CM4Stack install target. Use the per-module Makefiles for
everything else.

### CM4Stack

Prebuilt overlays and reference boot files are in `overlays/cm4stack/`. From
the repository root:

```sh
sudo make install_cm4stack
```

This installs the overlays to `/boot/overlays`, appends the `dtoverlay=` lines
to `/boot/config.txt`, and installs and loads the AW88298 driver
(`modules/aw882xx`). It expects the legacy `/boot` layout; on systems using
`/boot/firmware`, install the files manually as described in
[overlays/cm4stack/README.md](overlays/cm4stack/README.md).

The prebuilt `aw882xx_drv.ko` is 32-bit ARM; for 64-bit kernels, rebuild it
from `modules/aw882xx/src` as described in
[modules/aw882xx/README.md](modules/aw882xx/README.md). CM4Stack overlay
sources are in `modules/m5stack-cm4/`.

### Cardputer Zero

Cardputer Zero (Raspberry Pi CM0) support for the v3/V0.3 and v5/V0.5
revisions is in `modules/CardputerZero/`.

```sh
# Build overlays and modules; add CONFIG_CARDPUTERO_V0_5=y for v5
make -C modules/CardputerZero all

# Install overlays and drivers, including dependent peripheral modules
sudo make -C modules/CardputerZero install

# Update /boot/firmware/config.txt for the selected revision
sudo make -C modules/CardputerZero config_setup
```

`config_setup` downloads `/opt/rpi-config.py` and rewrites `config.txt`;
review the targets in
[modules/CardputerZero/Makefile](modules/CardputerZero/Makefile) before
running it.

#### Cardputer Zero serial keyboard (Cardputer-ADV over Grove UART)

The TCA8418 keypad driver has opt-in support for forwarding key events from a
Cardputer-ADV over the Grove UART into the CardputerZero built-in keypad input
device. Injection is **disabled by default**: add the boolean property
`m5stack,kbd-inject` to the `tca8418@34` device-tree node in your board overlay
to expose `/dev/cz_kbd_inject` and expand the keypad keybits.

The userspace receiver, protocol documentation, tools, and reference systemd
unit / APPLaunch drop-in live under
[scripts/kbd-serial/](scripts/kbd-serial/README.md). They are not installed by
the module Makefiles; copy and deploy them separately as needed. See
[scripts/kbd-serial/README.md](scripts/kbd-serial/README.md) for wiring
(3.3 V TTL, 115200 8N1, no 5 V), the `/dev/cz_kbd_inject` ABI,
udev/APPLaunch aliases, testing commands, and the reference deployment files.

### Cardputer.Q

Cardputer.Q support (module directory `modules/CardputerQ/`) covers the
M5IO-HUB host stack, the board overlay, audio, and userspace tools.

On a booted Cardputer.Q running the Arduino UNO Q Debian image, one command
builds and installs the complete stack, then configures the systemd-boot
CardputerZeroQ entry, merged DTB and kernel `video=` option:

```sh
sudo ./modules/CardputerQ/install.sh
```

It installs missing build prerequisites with `apt-get` (`gcc`, `make`, `cpp`,
`device-tree-compiler`, `kmod` and `linux-headers-$(uname -r)`), builds the
modules against the running kernel, installs the rootfs files, and updates the
ESP and `/etc/kernel/cmdline`. Reboot afterwards. See
[modules/CardputerQ/README.md](modules/CardputerQ/README.md) for the options
(including `--no-deps` and offline installs against a mounted rootfs + ESP),
the stock-entry fallback, and troubleshooting.

For a manual build, cross-build, or a custom pre-merged DTB:

```sh
# On the device: build the M5IO-HUB modules and overlay
make -C modules/CardputerQ all

# On the device: install modules, overlays, udev rules, UAPI, audio and tools
sudo make -C modules/CardputerQ install

# On the device: configure the merged DTB, boot entry, video= and boot-mode
sudo make -C modules/CardputerQ install-system

# Install a supplied, already merged DTB (the QRB2210 boot flow does not load
# DTBOs dynamically)
sudo make -C modules/CardputerQ install-dtb \
    DTB=merged.dtb DTB_INSTALL_PATH=/boot/efi/dtb/qcom/board.dtb
```

For a different kernel tree or a cross build, pass `KERNELDIR`, `KERNEL_OUT`,
`ARCH`, `CROSS_COMPILE`, and `ROOTFSPATH` as needed; run
`make -C modules/CardputerQ help` for the current target and variable list.
Related peripheral modules (`jd9852a`, `m5pmic`, `imu-1.0`, `bq27220-1.0`,
`tca8418-1.0`, `rx8130`) are separate modules listed below.

Cardputer.Q userspace helpers:

- `modules/CardputerQ/tools/m5io_hubdev.py` - `/dev/m5io-hubdev` GPIO fun-mode
  and UART3 bridge.
- `modules/CardputerQ/tools/m5io_hub_ota.py` - hub MCU firmware update.
- `modules/CardputerQ/tools/m5hub_main_probe.py` - raw-spidev hub probe.
- `scripts/cardputerq/device/spidev_iap_flash.py` - IAP firmware flash over
  spidev.
- Audio details, verification, and rollback:
  [modules/CardputerQ/audio/README.md](modules/CardputerQ/audio/README.md).

## Modules

| Module | Purpose | Target |
| --- | --- | --- |
| [CardputerZero](modules/CardputerZero/Makefile) | Board overlays (v3/v5), powerfail, audio, GPIO forwarder, LED rules | Cardputer Zero |
| [CardputerQ](modules/CardputerQ/README.md) | M5IO-HUB host stack, overlay, UAPI, audio stack, tools, installer | Cardputer.Q |
| [m5stack-cm4](modules/m5stack-cm4/Makefile) | CM4Stack overlay (display, touch, RTC) | CM4Stack |
| [aw882xx](modules/aw882xx/README.md) | AW88298 smart PA driver | CM4Stack |
| [jd9852a](modules/jd9852a/Makefile) | JD9852 MIPI-DSI panel driver and overlay | Cardputer.Q |
| [m5pmic](modules/m5pmic/README.md) | M5PM1 PMIC (GPIO, pinconf, hwmon, IRQ) | Cardputer.Q |
| [tca8418-1.0](modules/tca8418-1.0/Makefile) | TCA8418 keypad driver, FSM, keymap, udev rules, and opt-in serial-keyboard injection endpoint | Cardputer Zero, Cardputer.Q |
| [st7789v-1.0](modules/st7789v-1.0/Makefile) | ST7789V LCD, backlight, and MIPI-DBI panel drivers | Cardputer Zero |
| [es8389-1.0](modules/es8389-1.0/Makefile) | ES8389/ES8390 audio codec and simple amplifier | Cardputer Zero |
| [tpa6130](modules/tpa6130/Makefile) | TPA6130A2 headphone amplifier | Cardputer Zero |
| [m5ioe1-1.0](modules/m5ioe1-1.0/Makefile) | M5IOE1 I/O expander, ADC, and pinctrl | Cardputer Zero |
| [bq27220-1.0](modules/bq27220-1.0/Makefile) | BQ27220 fuel gauge driver, overlays, and profile tools | Cardputer Zero; also referenced by the Cardputer.Q overlay |
| [imu-1.0](modules/imu-1.0/Makefile) | BMI270 IMU and BMM350 magnetometer drivers, overlays, and tool | Cardputer Zero, Cardputer.Q (BMI270) |
| [lsm6ds3tr-1.0](modules/lsm6ds3tr-1.0/Makefile) | LSM6DS3TR-C IMU driver and overlay | Legacy Cardputer Zero |
| [rx8130](modules/rx8130/Makefile) | RX8130 RTC overlay | Cardputer Zero |

## Documentation

- [doc/README.md](doc/README.md) - product documentation index (CM4Stack,
  CoreMP135, UnitV3, and Linux guides; mostly Chinese).
- [overlays/cm4stack/README.md](overlays/cm4stack/README.md) - CM4Stack board
  support guide.
- [modules/aw882xx/README.md](modules/aw882xx/README.md) - AW882xx build and
  boot-loading instructions.
- [modules/CardputerQ/README.md](modules/CardputerQ/README.md) - Cardputer.Q
  online/offline install, boot configuration, and stock fallback.
- [modules/m5pmic/README.md](modules/m5pmic/README.md) - M5PM1 PMIC driver.
- [modules/CardputerQ/audio/README.md](modules/CardputerQ/audio/README.md) -
  Cardputer.Q audio stack.
- [scripts/kbd-serial/README.md](scripts/kbd-serial/README.md) -
  Cardputer-ADV Grove UART serial keyboard receiver: wiring, driver ABI,
  reference deployment files, and debugging.
- [scripts/kbd-serial/PROTOCOL.md](scripts/kbd-serial/PROTOCOL.md) -
  Grove serial keyboard protocol v1 and current firmware v2.1 extensions.

Build and install details for modules without a README are in their Makefiles.

## Examples

The examples under `examples/` are oriented toward CM4Stack:

- [examples/M5GFX/LGFX/](examples/M5GFX/LGFX/README.md) - CMake frame-buffer
  and SDL demos (uses the LovyanGFX submodule).
- `examples/Lvgl/` - LVGL demos (`Basic`, `SimpleClock`,
  `CM4Stack_lv_fbdev` submodules).
- [examples/QT/SimpleClock/](examples/QT/SimpleClock/README.md) - Qt/QML clock
  demo.

Run `git submodule update --init --recursive` before building the
submodule-based examples.

## Further Reading

- [Device Tree for Dummies (PDF)](https://elinux.org/images/f/f9/Petazzoni-device-tree-dummies_0.pdf)
- [Raspberry Pi: Configuration / device trees and overlays](https://www.raspberrypi.com/documentation/computers/configuration.html)
- [Linux kernel: Device Tree Overlay Notes](https://www.kernel.org/doc/html/latest/devicetree/overlay-notes.html)
- [U-Boot: Device Tree Overlays](https://docs.u-boot.org/en/latest/usage/fdt_overlays.html)
- [elinux: Device Tree What It Is](https://elinux.org/Device_Tree_What_It_Is)

## License

Licenses are declared per file via SPDX headers. Many M5Stack-authored files
use MIT; kernel-derived drivers retain their upstream GPL-2.0 (or compatible)
licenses. `COPYING` contains the Linux kernel licensing notice; check the SPDX
headers in individual files for the applicable license.

# Cardputer.Q (Arduino UNO Q)

Cardputer.Q support for the Arduino UNO Q (QRB2210 / qcm2290 + PM4125 carrier
board with M5IO-HUB): M5IO-HUB host drivers, keypad, JD9852 DSI panel, battery
gauge, IMU, PMIC, audio overrides, device-tree overlays, userspace tools, and
the systemd-boot/DTB installation.

`install.sh` is the single installer used both on a running device and by
image builders (for example `unoq-image-pipeline`). It owns the complete
driver and boot/system setup; the image pipeline only mounts the rootfs and
ESP and invokes this installer.

## Quick install (online)

Run as root on a booted Cardputer.Q:

```sh
git clone --recurse-submodules https://github.com/m5stack/m5stack-linux-dtoverlays
cd m5stack-linux-dtoverlays
sudo ./modules/CardputerQ/install.sh
```

The installer:

1. uses the running kernel (`uname -r`), the rootfs at `/`, the ESP at
   `/boot/efi`, overlays at `/boot/firmware/overlays` and the kernel cmdline
   at `/etc/kernel/cmdline` by default;
2. installs missing build prerequisites with `apt-get` (`gcc`, `make`, `cpp`,
   `device-tree-compiler`, `kmod` and `linux-headers-<kver>`), using
   `--no-install-recommends` to avoid upgrading the vendor glibc;
   if one configured apt repository is temporarily unreachable,
   `apt-get update` errors are reported as a warning and installation
   continues from the package lists that did update;
3. builds the modules against the target kernel headers, checks every
   installed module's `vermagic`, runs `depmod`, and installs the rootfs
   files;
4. merges the boot-kernel DTB and installs the merged DTB, the systemd-boot
   driver entry, the kernel `video=` option and
   `/usr/local/bin/cardputerzeroq-boot-mode` on the ESP/rootfs.

**Reboot afterwards** to load the new modules, merged DTB and kernel video
option. Rerunning the installer is safe: the `video=` token is only added
once, the stock boot entry is never changed, and the driver entry/merged DTB
are regenerated from the current inputs.

The Q boot flow requires an ESP mounted at `/boot/efi`, `/etc/kernel/cmdline`
and `/etc/kernel/entry-token`, and stock DTB/video overlay files that match
the ESP copies. The installer refuses to merge mismatched DTB inputs and
fails rather than overwrite the stock boot entry.

## What gets installed

Rootfs (for each kernel in `KVERS`):

| Path | Contents |
| --- | --- |
| `/lib/modules/<kver>/extra/m5io/` | `m5io-hub-*`, `tca8418_keypad_m5stack`, `panel-elida-jd9852a`, `m5_bq27xxx_battery*`, BMI270/BMM350, `m5pmic` |
| `/lib/modules/<kver>/updates/cardputerzeroq-audio/` | `snd-soc-pm4125.ko`, `snd-soc-wcd-mbhc.ko` (override the in-tree codecs) |
| `/lib/firmware/bmi270-init-data.fw` | BMI270 firmware |
| `/boot/firmware/overlays/` | `cardputerq-overlay.dtbo`, `jd9852a.dtbo` (merge inputs) |
| `/etc/udev/rules.d/` | CardputerQ keyboard/LCD rules and the TCA8418 keymap rule |
| `/usr/share/keymaps/` | `tca8418_keypad_m5stack_keymap.map` |
| `/usr/include/linux/m5io-hub-uapi.h` | Userspace OTA/ioctl UAPI header |
| `/usr/local/bin/` | `m5hub_main_probe.py`, `m5io_hubdev.py`, `m5io_hub_ota.py`, `cpq-audio-recover.sh` (`cardputerzeroq-boot-mode` is installed by the boot/system step below) |
| `/usr/share/alsa/ucm2/`, `/etc/wireplumber/` | CardputerQ UCM and S16 WirePlumber rule |
| `/etc/systemd/system/` | `cpq-audio-recover.service` and its `multi-user.target.wants` enable link (online: enabled with `systemctl`) |

Boot/ESP configuration:

| Path | Contents |
| --- | --- |
| `/boot/efi/dtb/qcom/qrb2210-arduino-imola-cardputerzeroq.dtb` | Merged DTB: stock `qrb2210-arduino-imola.dtb` + `qrb2210-arduino-imola-video_sound-usbc.dtbo` + `cardputerq-overlay.dtbo` + `jd9852a.dtbo` |
| `/boot/efi/loader/entries/cardputerzeroq.conf` | Driver entry derived from the stock entry; stock entry remains untouched |
| `/boot/efi/loader/loader.conf` | `default cardputerzeroq.conf` and `timeout <BOOT_TIMEOUT>` (default `0`) |
| `/etc/kernel/cmdline` | Existing kernel cmdline plus `video=DSI-1:320x170-16` once, so future `kernel-install` entries also carry it |
| `/usr/local/bin/cardputerzeroq-boot-mode` | Boot-scheme switch helper (baked with the configured entry/timeout) |

`cardputerzeroq-boot-mode` is installed by `scripts/install-system.sh`, not by
`make install`/`install-tools`; `install.sh --skip-system` therefore leaves it
alone. Offline/image builds bake `/boot/efi` as the helper's runtime ESP path;
online installs bake the `--esp` path that was used.

The merged DTB is validated before installation: SE0 SPI is `okay`, SE0 I2C
and the ANX7625 encoder are `disabled`, `spidev@0` is bound to
`m5stack,m5io-hub`, and the `elida,jd9852` panel and `m5stack,bq27220-m5`
battery node are present.

The default `video=DSI-1:320x170-16` makes the `msm_dpu` DRM fbdev expose
16bpp RGB565 (`/dev/fb0`, 320x170, stride 640) for Cardputer Zero
applications. Pass `--video-arg ""` (or set `BOOT_VIDEO_ARG=""`) to not add a
`video=` token; the upstream 32bpp XRGB8888 fbdev default is then kept. The
installer does not remove a `video=` token already present in
`/etc/kernel/cmdline`; remove it manually when switching an existing
installation to the 32bpp default.

## Options

Run `sudo ./modules/CardputerQ/install.sh --help` for the built-in summary.
Useful options and environment variables:

| Option / variable | Meaning |
| --- | --- |
| `--no-deps` / `--install-deps` | Never / always install missing apt build dependencies. Online default (`INSTALL_DEPS=auto`): install; with `ROOTFSPATH` set: fail if prerequisites are missing. |
| `--skip-build` | Only configure the boot/system state; do not compile or install rootfs files. |
| `--skip-system` | Only build/install the rootfs files; do not touch the DTB, ESP entries or `/etc/kernel/cmdline`. |
| `--kver KVER` | Single target kernel; defaults to `uname -r`. |
| `--kvers LIST` | Comma- or space-separated kernel list; defaults to `KVER`. |
| `--boot-kver KVER` | Kernel used for the merged DTB and DT overlays; must be in `KVERS`; defaults to `KVER`. |
| `--arch ARCH` | Kernel architecture for the module build; defaults to `uname -m`. In an emulated x86 chroot building arm64 modules pass `--arch arm64` (or set `ARCH=arm64`); for a true x86 cross-build also set `CROSS_COMPILE=aarch64-linux-gnu-`. |
| `--esp PATH` | ESP mountpoint; defaults to `/boot/efi` (or `$ROOTFSPATH/boot/efi`). |
| `--overlaydir PATH` | Overlay directory; defaults to `/boot/firmware/overlays` (or `$ROOTFSPATH/boot/firmware/overlays`). |
| `--kernel-cmdline PATH` | Kernel cmdline file; defaults to `/etc/kernel/cmdline` (or `$ROOTFSPATH/etc/kernel/cmdline`). |
| `--efi-entry NAME` | Driver systemd-boot entry name; defaults to `cardputerzeroq.conf`. |
| `--efi-timeout TIMEOUT` | `loader.conf` timeout; defaults to `0`. `menu-force`, `menu-hidden` and `menu-disabled` are accepted. |
| `--video-arg ARG` | Kernel cmdline token; defaults to `video=DSI-1:320x170-16`; an empty value disables adding it. |
| `ROOTFSPATH` | Mounted rootfs prefix for offline/image installs; defaults to empty (online `/`). `ROOTFSPATH=/` is the chroot/image-build case. |
| `KERNELDIR` | Explicit kernel headers tree; for multi-kernel builds each target kernel needs its own headers under `/lib/modules/<kver>/build` or `/usr/src/linux-headers-<kver>`. |

`KVER`, `KVERS`, `BOOT_KVER`, `ARCH`, `CROSS_COMPILE`, `ESP_PATH`, `OVERLAYDIR`,
`KERNEL_CMDLINE`, `BOOT_ENTRY`, `BOOT_TIMEOUT` and `BOOT_VIDEO_ARG` can also
be passed via the environment; CLI options take precedence. The
`install.sh` options are forwarded to `scripts/install-system.sh`.

## Offline / image-build install

Image builders mount the rootfs, mount the ESP at `<rootfs>/boot/efi`, and run
the same installer inside the arm64 chroot:

```sh
# inside the arm64 image chroot; ESP is already mounted at /boot/efi
ROOTFSPATH=/ \
ESP_PATH=/boot/efi \
OVERLAYDIR=/boot/firmware/overlays \
KERNEL_CMDLINE=/etc/kernel/cmdline \
KVERS="7.2.11-arduino1+" \
BOOT_KVER="7.2.11-arduino1+" \
./install.sh --no-deps --arch arm64
```

The image chroot must already contain the build prerequisites (the pipeline
installs `gcc`, `make`, `cpp`, `device-tree-compiler`, `kmod` and
`linux-headers-<kver>` before calling the installer) because the default for
offline mode is to refuse automatic apt installation. Pass `--install-deps`
if the chroot has apt/network and should install missing packages itself.

Offline behavior:

- `ROOTFSPATH` is prepended to every rootfs path (`depmod -b <root>` for a
  mounted prefix; `ROOTFSPATH=/` uses the chroot's `/`).
- `install-audio` creates the `multi-user.target.wants` service symlink instead
  of calling `systemctl` (which cannot work in the chroot).
- systemd-boot EFI variables are not touched; only `loader.conf` is written.
- The merged DTB/entry/boot-mode helper are still installed on the mounted
  ESP, and the stock entry is left untouched. The image builder should mount
  the ESP read-write at `<rootfs>/boot/efi`.

There is no `systemctl`/`bootctl` requirement offline. The installer still
requires `fdtoverlay`, `fdtget`, `cp`, `awk` and the other basic shell tools.

## Boot schemes and stock fallback

The stock ESP boot entry (for the boot kernel) is found through
`/etc/kernel/entry-token` (or by scanning entries) and is never modified.
The CardputerZeroQ entry is generated from it with the merged `devicetree`
line and the video option. `loader.conf` is set to the CardputerZeroQ entry
by default, so:

- **Driver scheme (default):** `cardputerzeroq.conf` boots the merged DTB and
  `video=DSI-1:320x170-16`.
- **Stock fallback:** hold a key during boot to open the systemd-boot menu, or
  run `sudo cardputerzeroq-boot-mode stock` and reboot.
- `sudo cardputerzeroq-boot-mode normal` (or `driver`) restores the default,
  and `sudo cardputerzeroq-boot-mode status` shows the current loader state and
  live device-tree state.

When running online, the installer also updates the systemd-boot EFI variables
with `bootctl` **if `/sys/firmware/efi/efivars` is writable**. If efivarfs is
read-only, only `loader.conf` is updated and the installer warns; an old
`LoaderEntryDefault` from a previously used device can still take precedence
until you run `cardputerzeroq-boot-mode driver` (or choose the entry in the
boot menu).

## Manual build targets

`make -C modules/CardputerQ help` lists the individual targets. The main
ones are:

```sh
# rootfs only: modules, overlays, rules, UAPI, audio, tools
sudo make -C modules/CardputerQ install

# boot/system state only: merged DTB, driver entry, video=, boot-mode helper
sudo make -C modules/CardputerQ install-system

# custom, already merged DTB
sudo make -C modules/CardputerQ install-dtb \
    DTB=merged.dtb DTB_INSTALL_PATH=/boot/efi/dtb/qcom/board.dtb
```

`install` and `install-system` accept `ROOTFSPATH`, `OVERLAYDIR`,
`ESP_PATH`, `KERNEL_CMDLINE`, `KVER`, `BOOT_ENTRY`, `BOOT_TIMEOUT`,
`BOOT_VIDEO_ARG`, `KERNELDIR`, `ARCH` and `CROSS_COMPILE`; see the Makefile
for the full list. For the audio codec details and the complete UCM setup, see
[audio/README.md](audio/README.md).

## Troubleshooting

- **`missing build prerequisites`**: install the listed packages on the device
  (or rerun without `--no-deps` so the installer runs `apt-get`). Kernel
  headers must be prepared (`/lib/modules/<kver>/build` or
  `/usr/src/linux-headers-<kver>` with `include/config/auto.conf`).
- **`apt-get update reported repository errors`**: at least one configured apt
  source failed (for example a vendor repository rejecting the client), but
  the installer still attempts the install with the package lists that did
  update. If `apt-get install` then fails, fix that repository or install the
  listed packages manually.
- **`ESP stock DTB differs from rootfs ...`** or the video/sound overlay
  mismatch: the rootfs kernel package and ESP DTB must come from the same
  image/kernel. Update the image or install the matching DTB before retrying;
  the installer will not merge mismatched inputs.
- **`bootctl ... Read-only file system`**: efivarfs is read-only; the file
  based boot configuration in `loader.conf`/`entries` is still updated. Use
  `cardputerzeroq-boot-mode driver` after boot if an old NVRAM default exists.
- **No 16bpp framebuffer after install**: reboot and check
  `cat /proc/cmdline` for `video=DSI-1:320x170-16` (or your `--video-arg`).
  The installer warns when the running kernel's cmdline does not yet contain
  the option.
- **Empty `--video-arg` still shows 16bpp after a previous install**: the
  installer intentionally leaves existing `/etc/kernel/cmdline` tokens alone;
  remove the old `video=...` token and re-run `install.sh --skip-build` (or
  recreate the image from the upstream source).
- **Kernel upgrade**: re-run `install.sh` after installing the new kernel (or
  rerun the image pipeline) so the modules, merged DTB and driver entry are
  regenerated for that kernel. `/etc/kernel/cmdline` already keeps the video
  token for future `kernel-install` entries.

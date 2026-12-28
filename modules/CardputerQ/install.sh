#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
#
# SPDX-License-Identifier: MIT
#
# CardputerQ installer.
#
# Online (run as root on a booted CardputerQ):
#   ./install.sh
#   Installs missing build dependencies (gcc/make/cpp/kernel headers/dtc/kmod),
#   compiles and installs the CardputerQ kernel modules and audio stack,
#   installs DT overlays/udev rules/UAPI/tools, then configures the merged
#   DTB, the systemd-boot driver entry, video=DSI-1:320x170-16 in the kernel
#   command line and the boot scheme helper. Reboot afterwards.
#
# Offline/image build (rootfs mounted at / inside a chroot, ESP at /boot/efi):
#   ./install.sh --no-deps
#   The same install path is used; pipeline stages mount the images and call
#   this entry point instead of duplicating the driver/boot logic.
#
# Useful options:
#   --no-deps / --install-deps   control automatic apt dependency installation
#   --skip-build                 only configure the boot/system state
#   --skip-system                only build/install rootfs files
#   --kver KVER / --kvers LIST / --boot-kver KVER
#   --arch ARCH                  arm64 (default on Q; required in x86 chroot)
#   --esp PATH                   ESP mountpoint (default /boot/efi)
#   --overlaydir PATH            overlay directory (default /boot/firmware/overlays)
#   --efi-entry NAME             driver systemd-boot entry (cardputerzeroq.conf)
#   --efi-timeout TIMEOUT        loader.conf timeout (0)
#   --video-arg ARG              kernel cmdline token (video=DSI-1:320x170-16;
#                                pass an empty string to leave video= unset)
#   --kernel-cmdline PATH        /etc/kernel/cmdline
#
set -euo pipefail

DIR="$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)"
KERNELDIR_OVERRIDE="${KERNELDIR:-}"
ROOTFSPATH="${ROOTFSPATH:-}"
KVER="${KVER:-}"
KVERS="${KVERS:-}"
BOOT_KVER="${BOOT_KVER:-}"
ARCH="${ARCH:-}"
CROSS_COMPILE="${CROSS_COMPILE:-}"
ESP_PATH="${ESP_PATH:-}"
OVERLAYDIR="${OVERLAYDIR:-}"
KERNEL_CMDLINE="${KERNEL_CMDLINE:-}"
BOOT_ENTRY="${BOOT_ENTRY:-}"
BOOT_TIMEOUT="${BOOT_TIMEOUT:-}"
if [ -z "${BOOT_VIDEO_ARG+x}" ]; then
    BOOT_VIDEO_ARG="video=DSI-1:320x170-16"
fi
INSTALL_DEPS="${INSTALL_DEPS:-auto}"
SKIP_BUILD=0
SKIP_SYSTEM=0

log() { printf '[cardputerq-install] %s\n' "$*"; }
warn() { printf '[cardputerq-install] WARN: %s\n' "$*" >&2; }
die() { printf '[cardputerq-install] ERROR: %s\n' "$*" >&2; exit 1; }

usage() {
    sed -n '6,/^set -euo pipefail$/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'
}

while [ "$#" -gt 0 ]; do
    case "$1" in
        --no-deps) INSTALL_DEPS=no ;;
        --install-deps) INSTALL_DEPS=yes ;;
        --skip-build) SKIP_BUILD=1 ;;
        --skip-system) SKIP_SYSTEM=1 ;;
        --kver)
            KVER="${2:?--kver needs a value}"
            KVERS=""
            shift
            ;;
        --kvers) KVERS="${2:?--kvers needs a value}"; shift ;;
        --boot-kver) BOOT_KVER="${2:?--boot-kver needs a value}"; shift ;;
        --arch) ARCH="${2:?--arch needs a value}"; shift ;;
        --esp) ESP_PATH="${2:?--esp needs a value}"; shift ;;
        --overlaydir) OVERLAYDIR="${2:?--overlaydir needs a value}"; shift ;;
        --efi-entry) BOOT_ENTRY="${2:?--efi-entry needs a value}"; shift ;;
        --efi-timeout) BOOT_TIMEOUT="${2:?--efi-timeout needs a value}"; shift ;;
        --video-arg)
            [ "$#" -ge 2 ] || die "--video-arg needs a value (use an empty string to disable)"
            BOOT_VIDEO_ARG="$2"
            shift
            ;;
        --kernel-cmdline) KERNEL_CMDLINE="${2:?--kernel-cmdline needs a value}"; shift ;;
        -h | --help) usage; exit 0 ;;
        *) die "unknown argument: $1 (try --help)" ;;
    esac
    shift
done

[ "$(id -u)" -eq 0 ] || die "please run as root"

ROOT="${ROOTFSPATH%/}"

if [ -z "$KVER" ]; then
    KVER="$(uname -r)"
fi
KVERS="${KVERS:-$KVER}"
BOOT_KVER="${BOOT_KVER:-$KVER}"
if [ -z "$ARCH" ]; then
    ARCH="$(uname -m)"
fi
case "$ARCH" in
    aarch64 | arm64) ARCH=arm64 ;;
    x86_64 | amd64) ARCH=x86_64 ;;
esac
ESP_PATH="${ESP_PATH:-${ROOT}/boot/efi}"
OVERLAYDIR="${OVERLAYDIR:-${ROOT}/boot/firmware/overlays}"
KERNEL_CMDLINE="${KERNEL_CMDLINE:-${ROOT}/etc/kernel/cmdline}"
BOOT_ENTRY="${BOOT_ENTRY:-cardputerzeroq.conf}"
BOOT_TIMEOUT="${BOOT_TIMEOUT:-0}"

read -r -a kvers <<<"${KVERS//,/ }"
[ "${#kvers[@]}" -gt 0 ] || die "KVERS is empty"
case " ${kvers[*]} " in
    *" $BOOT_KVER "*) ;;
    *) die "boot kernel $BOOT_KVER is not in KVERS: ${kvers[*]}" ;;
esac

kernel_dir() {
    local kver="$1"
    local d
    if [ -n "$KERNELDIR_OVERRIDE" ] && [ "${#kvers[@]}" -eq 1 ]; then
        printf '%s\n' "$KERNELDIR_OVERRIDE"
        return 0
    fi
    for d in "$ROOT/lib/modules/$kver/build" "$ROOT/usr/src/linux-headers-$kver"; do
        if [ -f "$d/Makefile" ]; then
            printf '%s\n' "$d"
            return 0
        fi
    done
    return 1
}

declare -a missing_tools=()
declare -a missing_pkgs=()
add_tool() {
    local t="$1" x
    for x in "${missing_tools[@]}"; do
        [ "$x" = "$t" ] && return 0
    done
    missing_tools+=("$t")
}
add_pkg() {
    local p="$1" x
    for x in "${missing_pkgs[@]}"; do
        [ "$x" = "$p" ] && return 0
    done
    missing_pkgs+=("$p")
}

check_prerequisites() {
    local c kver
    missing_tools=()
    missing_pkgs=()
    for c in gcc make cpp dtc fdtoverlay fdtget; do
        if ! command -v "$c" >/dev/null 2>&1; then
            add_tool "$c"
            case "$c" in
                gcc | make | cpp) add_pkg "$c" ;;
                *) add_pkg device-tree-compiler ;;
            esac
        fi
    done
    for c in depmod modinfo; do
        if ! command -v "$c" >/dev/null 2>&1; then
            add_tool "$c"
            add_pkg kmod
        fi
    done
    for kver in "${kvers[@]}"; do
        if ! kernel_dir "$kver" >/dev/null; then
            add_tool "linux-headers-$kver"
            add_pkg "linux-headers-$kver"
        fi
    done
}

ensure_prerequisites() {
    check_prerequisites
    if [ "${#missing_tools[@]}" -eq 0 ]; then
        return 0
    fi

    if [ "$INSTALL_DEPS" = "auto" ]; then
        if [ -z "$ROOTFSPATH" ]; then
            INSTALL_DEPS=yes
        else
            INSTALL_DEPS=no
        fi
    fi
    if [ "$INSTALL_DEPS" != "yes" ]; then
        die "missing build prerequisites: ${missing_tools[*]}; install packages: ${missing_pkgs[*]} (or allow automatic installation)"
    fi
    command -v apt-get >/dev/null 2>&1 ||
        die "missing build prerequisites: ${missing_tools[*]}, and apt-get is not available"
    log "Installing missing build dependencies: ${missing_pkgs[*]}"
    # A vendor repository can be temporarily unreachable or reject clients
    # (for example after a mirror/credential change). The package lists that
    # did update are still usable, so warn and let apt-get install decide
    # whether the required packages are available.
    if ! DEBIAN_FRONTEND=noninteractive apt-get update; then
        warn "apt-get update reported repository errors; continuing with the available package lists"
    fi
    # --no-install-recommends keeps gcc from pulling libc6-dev and upgrading
    # the vendor glibc package set.
    DEBIAN_FRONTEND=noninteractive \
        apt-get install -y --no-install-recommends "${missing_pkgs[@]}"
    check_prerequisites
    if [ "${#missing_tools[@]}" -ne 0 ]; then
        die "build prerequisites still missing after apt: ${missing_tools[*]}"
    fi
}

clean_module_objects() {
    find "$DIR" "$DIR/../tca8418-1.0" "$DIR/../jd9852a" "$DIR/../bq27220-1.0" \
        "$DIR/../imu-1.0" "$DIR/../m5pmic" \
        \( -name '*.o' -o -name '*.ko' -o -name '*.mod' -o -name '*.mod.c' \
        -o -name '.*.cmd' -o -name 'modules.order' -o -name 'Module.symvers' \) \
        -delete 2>/dev/null || true
}

verify_modules() {
    local kver="$1"
    local moddir ko vm
    for moddir in "$ROOT/lib/modules/$kver/extra" \
        "$ROOT/lib/modules/$kver/updates/cardputerzeroq-audio"; do
        [ -d "$moddir" ] || die "module directory missing after install: $moddir"
        while IFS= read -r ko; do
            vm="$(modinfo -F vermagic "$ko" 2>/dev/null || true)"
            case "$vm" in
                "$kver "*) ;;
                *) die "vermagic mismatch in $ko: '${vm:-<empty>}' (expected '$kver ')" ;;
            esac
        done < <(find "$moddir" -type f -name '*.ko' | sort)
    done
}

if [ "$SKIP_BUILD" -eq 0 ]; then
    ensure_prerequisites

    # An older cpQ layout installed the panel driver in extra/. Remove that
    # copy before depmod indexes the kernel's module tree so modules.dep cannot
    # keep pointing at a file removed later.
    for kver in "${kvers[@]}"; do
        rm -f "$ROOT/lib/modules/$kver/extra/panel-elida-jd9852a.ko"
    done

    for kver in "${kvers[@]}"; do
        kdir="$(kernel_dir "$kver")" || die "kernel headers not found for $kver"
        [ -f "$kdir/Makefile" ] || die "kernel headers incomplete: $kdir/Makefile missing"
        [ -f "$kdir/include/config/auto.conf" ] ||
            die "kernel headers not prepared: $kdir/include/config/auto.conf missing"
        log "== kernel $kver ($kdir)"
        clean_module_objects
        make -C "$DIR" \
            ARCH="$ARCH" CROSS_COMPILE="$CROSS_COMPILE" \
            KERNELDIR="$kdir" KVER="$kver" \
            ROOTFSPATH="$ROOTFSPATH" \
            EXTRADIR="/lib/modules/$kver/extra/m5io" \
            OVERLAYDIR="$OVERLAYDIR" \
            install-drivers
        verify_modules "$kver"
        if [ -z "$ROOTFSPATH" ] || [ "$ROOTFSPATH" = "/" ]; then
            depmod -a "$kver"
        else
            depmod -b "$ROOT" -a "$kver"
        fi
    done

    boot_kdir="$(kernel_dir "$BOOT_KVER")" || die "kernel headers not found for boot kernel $BOOT_KVER"
    log "Installing DT overlays, udev rules and UAPI header"
    make -C "$DIR" \
        ARCH="$ARCH" CROSS_COMPILE="$CROSS_COMPILE" \
        KERNELDIR="$boot_kdir" KVER="$BOOT_KVER" \
        ROOTFSPATH="$ROOTFSPATH" \
        EXTRADIR="/lib/modules/$BOOT_KVER/extra/m5io" \
        OVERLAYDIR="$OVERLAYDIR" \
        install-dtbs install-rules install-uapi

    # QRB2210 keypad node lives in cardputerq-overlay.dts; the Raspberry Pi
    # overlay installed by install-tca8418 cannot be merged into this DTB.
    # Also remove files left by the old cpQ layout so reruns stay clean.
    rm -f "$OVERLAYDIR/tca8418_m5stack.dtbo" \
        "$OVERLAYDIR/cardputerzeroq-overlay.dtbo" \
        "$ROOT/etc/udev/rules.d/99-cardputerzeroq-keyboard.rules" \
        "$ROOT/etc/udev/rules.d/99-cardputer-zero-keyboard.rules"

    log "Installing CardputerQ userspace tools"
    for tool in "$DIR"/tools/*.py; do
        [ -f "$tool" ] || continue
        install -D -m 0755 "$tool" "$ROOT/usr/local/bin/$(basename "$tool")"
    done

    if [ -n "$ROOTFSPATH" ]; then
        # Offline image build: do the systemctl enable equivalent without a
        # running systemd. Online install-audio already enables the recovery service.
        install -d "$ROOT/etc/systemd/system/multi-user.target.wants"
        ln -sf ../cpq-audio-recover.service \
            "$ROOT/etc/systemd/system/multi-user.target.wants/cpq-audio-recover.service"
    fi

    [ -f "$ROOT/lib/firmware/bmi270-init-data.fw" ] ||
        die "missing IMU firmware after install: $ROOT/lib/firmware/bmi270-init-data.fw"
fi

if [ "$SKIP_SYSTEM" -eq 0 ]; then
    log "Configuring merged DTB, systemd-boot and kernel command line"
    ROOTFSPATH="$ROOTFSPATH" \
        ESP_PATH="$ESP_PATH" \
        OVERLAYDIR="$OVERLAYDIR" \
        KERNEL_CMDLINE="$KERNEL_CMDLINE" \
        KVER="$BOOT_KVER" \
        BOOT_ENTRY="$BOOT_ENTRY" \
        BOOT_TIMEOUT="$BOOT_TIMEOUT" \
        BOOT_VIDEO_ARG="$BOOT_VIDEO_ARG" \
        "$DIR/scripts/install-system.sh"
fi

if [ -z "$ROOTFSPATH" ]; then
    log "CardputerQ drivers and boot configuration installed."
    log "Reboot to load the new modules, merged DTB and kernel video option."
else
    log "CardputerQ rootfs and boot configuration installed for: ${kvers[*]}"
fi

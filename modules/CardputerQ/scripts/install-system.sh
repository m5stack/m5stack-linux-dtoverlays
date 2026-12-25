#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
#
# SPDX-License-Identifier: MIT
#
# Configure CardputerQ boot/system state on a running device or on a mounted
# rootfs + ESP (image-build chroot).
#
# What it installs/updates:
#   - merged DTB on ESP: /dtb/qcom/qrb2210-arduino-imola-cardputerzeroq.dtb
#   - driver systemd-boot entry derived from the stock entry (stock untouched)
#   - BOOT_VIDEO_ARG appended once to /etc/kernel/cmdline and to the driver
#     entry options (default video=DSI-1:320x170-16 for 16bpp RGB565 fbdev)
#   - loader.conf default/timeout (and EFI variables when running online)
#   - /usr/local/bin/cardputerzeroq-boot-mode
#
# Online:
#   sudo ./scripts/install-system.sh
#
# Offline/image build (rootfs mounted at / inside a chroot, ESP at /boot/efi):
#   ROOTFSPATH=/ ESP_PATH=/boot/efi KVER=7.2.11-arduino1+ ./scripts/install-system.sh
#
set -euo pipefail

ROOTFSPATH="${ROOTFSPATH:-}"
ROOT="${ROOTFSPATH%/}"
ESP_PATH="${ESP_PATH:-${ROOT}/boot/efi}"
OVERLAYDIR="${OVERLAYDIR:-${ROOT}/boot/firmware/overlays}"
KERNEL_CMDLINE="${KERNEL_CMDLINE:-${ROOT}/etc/kernel/cmdline}"
KVER="${KVER:-$(uname -r)}"
BOOT_ENTRY="${BOOT_ENTRY:-cardputerzeroq.conf}"
BOOT_TIMEOUT="${BOOT_TIMEOUT:-0}"
if [ -z "${BOOT_VIDEO_ARG+x}" ]; then
    BOOT_VIDEO_ARG="video=DSI-1:320x170-16"
fi
DTB_NAME="${DTB_NAME:-qrb2210-arduino-imola-cardputerzeroq.dtb}"
BOOT_TITLE="${BOOT_TITLE:-Debian GNU/Linux 13 (trixie) - CardputerZeroQ}"

SCRIPT_DIR="$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)"
TOOLS_DIR="$(CDPATH= cd -- "$SCRIPT_DIR/../tools" && pwd)"

log() { printf '[cardputerq-system] %s\n' "$*"; }
warn() { printf '[cardputerq-system] WARN: %s\n' "$*" >&2; }
die() { printf '[cardputerq-system] ERROR: %s\n' "$*" >&2; exit 1; }

[ "$(id -u)" -eq 0 ] || die "please run as root"

for cmd in awk sed grep tr cmp install mktemp basename dirname find tail \
    fdtoverlay fdtget sync; do
    command -v "$cmd" >/dev/null 2>&1 || die "missing required tool: $cmd"
done

case "$BOOT_ENTRY" in
    *.conf) ;;
    *) BOOT_ENTRY="${BOOT_ENTRY}.conf" ;;
esac
[[ "$BOOT_ENTRY" =~ ^[A-Za-z0-9][A-Za-z0-9._+-]*\.conf$ ]] ||
    die "invalid BOOT_ENTRY: $BOOT_ENTRY"
[[ "$BOOT_TIMEOUT" =~ ^(menu-force|menu-hidden|menu-disabled|[0-9]+)$ ]] ||
    die "invalid BOOT_TIMEOUT: $BOOT_TIMEOUT"
[[ "$DTB_NAME" =~ ^[A-Za-z0-9][A-Za-z0-9._+-]*\.dtb$ ]] ||
    die "invalid DTB_NAME: $DTB_NAME"
if [ -n "$BOOT_VIDEO_ARG" ]; then
    [[ "$BOOT_VIDEO_ARG" =~ ^video=[A-Za-z0-9_.:+,@=-]+$ ]] ||
        die "invalid BOOT_VIDEO_ARG: $BOOT_VIDEO_ARG"
fi

ESP_ENTRY_DIR="$ESP_PATH/loader/entries"
ESP_LOADER="$ESP_PATH/loader/loader.conf"
ESP_DTB_DIR="$ESP_PATH/dtb/qcom"
[ -d "$ESP_ENTRY_DIR" ] || die "ESP loader entries directory not found: $ESP_ENTRY_DIR"
[ -f "$ESP_LOADER" ] || die "ESP loader.conf not found: $ESP_LOADER"
[ -d "$ESP_DTB_DIR" ] || die "ESP DTB directory not found: $ESP_DTB_DIR"

BASE_DIR="$ROOT/usr/lib/linux-image-$KVER/qcom"
BASE_DTB="$BASE_DIR/qrb2210-arduino-imola.dtb"
VIDEO_DTBO="$BASE_DIR/qrb2210-arduino-imola-video_sound-usbc.dtbo"
CPQ_DTBO="$OVERLAYDIR/cardputerq-overlay.dtbo"
JD_DTBO="$OVERLAYDIR/jd9852a.dtbo"
ESP_BASE_DTB="$ESP_DTB_DIR/qrb2210-arduino-imola.dtb"
ESP_VIDEO_DTBO="$ESP_DTB_DIR/qrb2210-arduino-imola-video_sound-usbc.dtbo"

for f in "$BASE_DTB" "$VIDEO_DTBO" "$CPQ_DTBO" "$JD_DTBO"; do
    [ -f "$f" ] || die "missing DTB input: $f"
done
[ -f "$ESP_BASE_DTB" ] || die "stock DTB not found on ESP: $ESP_BASE_DTB"
[ -f "$ESP_VIDEO_DTBO" ] || die "video/sound overlay not found on ESP: $ESP_VIDEO_DTBO"
cmp -s "$ESP_BASE_DTB" "$BASE_DTB" ||
    die "ESP stock DTB differs from rootfs $BASE_DTB; refusing to merge a mismatched base"
cmp -s "$ESP_VIDEO_DTBO" "$VIDEO_DTBO" ||
    die "ESP video/sound overlay differs from rootfs $VIDEO_DTBO; refusing to merge mismatched inputs"

CLEANUP_DIR="$(mktemp -d)"
trap 'rm -rf "$CLEANUP_DIR"' EXIT

# --- Merged DTB -------------------------------------------------------------
log "Merging DTB for kernel $KVER"
fdtoverlay -i "$BASE_DTB" -o "$CLEANUP_DIR/merged-video.dtb" "$VIDEO_DTBO"
fdtoverlay -i "$CLEANUP_DIR/merged-video.dtb" \
    -o "$CLEANUP_DIR/merged-cardputerq.dtb" "$CPQ_DTBO"
fdtoverlay -i "$CLEANUP_DIR/merged-cardputerq.dtb" \
    -o "$CLEANUP_DIR/$DTB_NAME" "$JD_DTBO"

MERGED_DTB="$CLEANUP_DIR/$DTB_NAME"
[ "$(fdtget "$MERGED_DTB" /soc@0/geniqup@4ac0000/spi@4a80000 status)" = "okay" ] ||
    die "merged DTB: SE0 SPI is not enabled"
[ "$(fdtget "$MERGED_DTB" /soc@0/geniqup@4ac0000/i2c@4a80000 status)" = "disabled" ] ||
    die "merged DTB: SE0 I2C is still enabled"
[ "$(fdtget "$MERGED_DTB" /soc@0/geniqup@4ac0000/i2c@4a84000/encoder@58 status)" = "disabled" ] ||
    die "merged DTB: ANX7625 bridge is still enabled"
[ "$(fdtget "$MERGED_DTB" /soc@0/geniqup@4ac0000/spi@4a80000/spidev@0 compatible)" = "m5stack,m5io-hub" ] ||
    die "merged DTB: SE0 spidev@0 is not bound to m5stack,m5io-hub"
grep -a -q 'elida,jd9852' "$MERGED_DTB" || die "merged DTB misses the JD9852 panel"
grep -a -q 'm5stack,m5io-hub' "$MERGED_DTB" || die "merged DTB misses the M5IO-HUB node"
grep -a -q 'm5stack,bq27220-m5' "$MERGED_DTB" || die "merged DTB misses the M5Stack BQ27220 node"
install -m 0644 "$MERGED_DTB" "$ESP_DTB_DIR/$DTB_NAME"
log "Installed merged DTB: $ESP_DTB_DIR/$DTB_NAME"

# --- Stock entry lookup -----------------------------------------------------
ENTRY_TOKEN=""
if [ -f "$ROOT/etc/kernel/entry-token" ]; then
    ENTRY_TOKEN="$(tr -d '[:space:]' <"$ROOT/etc/kernel/entry-token")"
fi

STOCK_ENTRY=""
if [ -n "$ENTRY_TOKEN" ] && [ -f "$ESP_ENTRY_DIR/$ENTRY_TOKEN-$KVER.conf" ]; then
    STOCK_ENTRY="$ESP_ENTRY_DIR/$ENTRY_TOKEN-$KVER.conf"
else
    while IFS= read -r candidate; do
        base="$(basename "$candidate")"
        case "$base" in
            "$BOOT_ENTRY" | cardputerzeroq*.conf) continue ;;
        esac
        candidate_dt="$(awk '!/^[[:space:]]*#/ && $1 == "devicetree" { print $2; exit }' "$candidate")"
        [ -z "$candidate_dt" ] || continue
        entry_version="$(awk '$1 == "version" { print $2; exit }' "$candidate")"
        if { [ -n "$ENTRY_TOKEN" ] && [ "$base" = "$ENTRY_TOKEN-$KVER.conf" ]; } ||
            [ "$entry_version" = "$KVER" ]; then
            STOCK_ENTRY="$candidate"
            break
        fi
    done < <(find "$ESP_ENTRY_DIR" -maxdepth 1 -type f -name '*.conf' | sort)
fi
[ -n "$STOCK_ENTRY" ] || die "stock boot entry for kernel $KVER not found in $ESP_ENTRY_DIR"
STOCK_ID="$(basename "$STOCK_ENTRY")"
[ "$BOOT_ENTRY" != "$STOCK_ID" ] ||
    die "BOOT_ENTRY ($BOOT_ENTRY) would overwrite the stock boot entry"
STOCK_DT="$(awk '!/^[[:space:]]*#/ && $1 == "devicetree" { print $2; exit }' "$STOCK_ENTRY")"
[ -z "$STOCK_DT" ] || die "stock entry $STOCK_ID unexpectedly has a devicetree line: $STOCK_DT"
log "Stock boot entry: $STOCK_ID"

# --- Kernel cmdline for future kernel-install entries -----------------------
if [ -n "$BOOT_VIDEO_ARG" ]; then
    [ -f "$KERNEL_CMDLINE" ] ||
        die "missing kernel cmdline file: $KERNEL_CMDLINE (cannot add $BOOT_VIDEO_ARG)"
    if tr -s '[:space:]' '\n' <"$KERNEL_CMDLINE" | grep -qxF -- "$BOOT_VIDEO_ARG"; then
        log "$KERNEL_CMDLINE already contains $BOOT_VIDEO_ARG"
    else
        printf ' %s\n' "$BOOT_VIDEO_ARG" >>"$KERNEL_CMDLINE"
        log "Appended $BOOT_VIDEO_ARG to $KERNEL_CMDLINE"
    fi
fi

# --- Driver systemd-boot entry ----------------------------------------------
sed -e '/^devicetree[[:space:]]/d' \
    -e "s|^title[[:space:]].*|title      $BOOT_TITLE|" \
    "$STOCK_ENTRY" | awk -v opt="$BOOT_VIDEO_ARG" '
        /^options[[:space:]]/ {
            if (opt != "" && index(" " $0 " ", " " opt " ") == 0)
                $0 = $0 " " opt
            print
            seen = 1
            next
        }
        { print }
        END {
            if (opt != "" && !seen)
                print "options     " opt
        }
    ' >"$CLEANUP_DIR/$BOOT_ENTRY"
if [ -n "$(tail -c 1 "$CLEANUP_DIR/$BOOT_ENTRY")" ]; then
    printf '\n' >>"$CLEANUP_DIR/$BOOT_ENTRY"
fi
printf 'devicetree /dtb/qcom/%s\n' "$DTB_NAME" >>"$CLEANUP_DIR/$BOOT_ENTRY"
install -m 0644 "$CLEANUP_DIR/$BOOT_ENTRY" "$ESP_ENTRY_DIR/$BOOT_ENTRY"
log "Installed driver boot entry: $ESP_ENTRY_DIR/$BOOT_ENTRY"

awk -v def="$BOOT_ENTRY" -v timeout="$BOOT_TIMEOUT" '
    /^default[[:space:]]/ { next }
    /^timeout[[:space:]]/ { next }
    { print }
    END {
        print "default " def
        print "timeout " timeout
    }
' "$ESP_LOADER" >"$CLEANUP_DIR/loader.conf"
install -m 0644 "$CLEANUP_DIR/loader.conf" "$ESP_LOADER"
log "Set loader.conf default=$BOOT_ENTRY timeout=$BOOT_TIMEOUT"

# --- Boot scheme switch helper ----------------------------------------------
BOOT_MODE_SRC="$TOOLS_DIR/cardputerzeroq-boot-mode"
[ -f "$BOOT_MODE_SRC" ] || die "missing boot-mode helper: $BOOT_MODE_SRC"
# Image builds install for the runtime mountpoint; online installs bake the
# --esp path so the installed helper edits the ESP that was actually used.
BOOT_MODE_ESP_PATH="/boot/efi"
if [ -z "$ROOTFSPATH" ]; then
    BOOT_MODE_ESP_PATH="$ESP_PATH"
    [[ "$BOOT_MODE_ESP_PATH" =~ ^/[A-Za-z0-9._+@/-]+$ ]] ||
        die "ESP path cannot be baked into the boot-mode helper: $BOOT_MODE_ESP_PATH"
fi
awk -v entry="$BOOT_ENTRY" -v timeout="$BOOT_TIMEOUT" -v esp="$BOOT_MODE_ESP_PATH" '
    /^DRIVER_ENTRY=/ { print "DRIVER_ENTRY=\"" entry "\""; next }
    /^BOOT_TIMEOUT=/ { print "BOOT_TIMEOUT=\"" timeout "\""; next }
    /^CPQ_ESP_PATH=/ { print "CPQ_ESP_PATH=\"${CPQ_ESP_PATH:-" esp "}\""; next }
    { print }
' "$BOOT_MODE_SRC" >"$CLEANUP_DIR/cardputerzeroq-boot-mode"
install -D -m 0755 "$CLEANUP_DIR/cardputerzeroq-boot-mode" \
    "$ROOT/usr/local/bin/cardputerzeroq-boot-mode"
log "Installed $ROOT/usr/local/bin/cardputerzeroq-boot-mode"

# --- EFI variables (online only) --------------------------------------------
if [ -z "$ROOTFSPATH" ] && [ -d /sys/firmware/efi/efivars ] &&
    command -v bootctl >/dev/null 2>&1; then
    if [ -w /sys/firmware/efi/efivars ]; then
        efi_ok=1
        bootctl --esp-path="$ESP_PATH" set-default "$BOOT_ENTRY" >/dev/null 2>&1 || {
            warn "bootctl set-default failed; loader.conf was updated"
            efi_ok=0
        }
        bootctl --esp-path="$ESP_PATH" set-timeout "$BOOT_TIMEOUT" >/dev/null 2>&1 || {
            warn "bootctl set-timeout failed; loader.conf keeps timeout $BOOT_TIMEOUT"
            efi_ok=0
        }
        if [ "$efi_ok" -eq 1 ]; then
            log "Updated systemd-boot EFI variables (default=$BOOT_ENTRY timeout=$BOOT_TIMEOUT)"
        fi
    else
        warn "EFI variables are read-only; only loader.conf was updated (default=$BOOT_ENTRY timeout=$BOOT_TIMEOUT)"
    fi
fi

if [ -z "$ROOTFSPATH" ] && [ -n "$BOOT_VIDEO_ARG" ] && [ -r /proc/cmdline ]; then
    if ! tr -s '[:space:]' '\n' </proc/cmdline | grep -qxF -- "$BOOT_VIDEO_ARG"; then
        warn "current /proc/cmdline lacks $BOOT_VIDEO_ARG; reboot to apply the 16bpp fbdev"
    fi
fi

sync
log "System boot configuration updated (kernel $KVER, ESP $ESP_PATH)"

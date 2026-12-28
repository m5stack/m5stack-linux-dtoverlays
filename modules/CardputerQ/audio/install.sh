#!/bin/sh
# SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
#
# SPDX-License-Identifier: MIT

# Install the CardputerZeroQ audio stack on the device (run as root on the
# Arduino UNO Q itself; the kernel headers for the running kernel must be
# installed under /lib/modules/$(uname -r)/build).
#
#   ./install.sh            kernel modules + UCM + WirePlumber rule + recovery service
#   ./install.sh --no-kernel  skip building/installing the codec modules
#
# Reboot afterwards so the patched codec modules are loaded.
set -e

if [ "$(id -u)" -ne 0 ]; then
    echo "please run as root" >&2
    exit 1
fi

BUILD_KERNEL=1
[ "$1" = "--no-kernel" ] && BUILD_KERNEL=0

cd "$(dirname "$0")"
KVER=$(uname -r)

if [ "$BUILD_KERNEL" -eq 1 ]; then
    make -C kernel KVER="$KVER" install
    make -C kernel clean >/dev/null
fi

install -Dm644 ucm/Arduino-Imola-1.0.conf  /usr/share/alsa/ucm2/conf.d/qcm2290/Arduino-Imola-1.0.conf
install -Dm644 ucm/Arduino-Imola-HiFi.conf /usr/share/alsa/ucm2/Qualcomm/qcm2290/Arduino-Imola-HiFi.conf
install -Dm644 system/50-cpq-s16.conf      /etc/wireplumber/wireplumber.conf.d/50-cpq-s16.conf
install -Dm755 system/cpq-audio-recover.sh    /usr/local/bin/cpq-audio-recover.sh
install -Dm644 system/cpq-audio-recover.service /etc/systemd/system/cpq-audio-recover.service

systemctl daemon-reload
systemctl enable cpq-audio-recover.service

echo "installed. reboot to load the codec modules and apply the recovery service."

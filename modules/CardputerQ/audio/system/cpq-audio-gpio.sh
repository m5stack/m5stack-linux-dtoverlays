#!/bin/sh
# SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
#
# SPDX-License-Identifier: MIT

# cpQ / Arduino-Imola audio GPIO enables.
#
# MIC_EN  (m5io-hub GPIO7)  -> U49 EN -> AU_1V8
#   AU_1V8 powers U21 (LMD4020 PDM DMIC), U22 (headset MIC analog switch) and
#   the HS_DET pull-up. It must be high before PipeWire/ACP probes the jack,
#   otherwise "Mic Jack" never asserts and the DMIC is silent.
#
# AMP_EN  (m5io-hub GPIO11) -> AW8737A speaker amplifier enable (active high)
#
# MIC_SW  (m5io-hub GPIO15) -> U22 CTIA/OMTP select; leave it alone unless the
#   headset uses the other pinout. Example: gpioset -t0 -c <chip> MIC_SW=0
#
# libgpiod v2: "-t0" sets the value and exits; the m5io-hub expander keeps the
# output latched.
#
# NOTE: the m5io-hub-gpio chip number is NOT stable across boots (it can be
# gpiochip2/gpiochip3/...), and the chip may probe several seconds after this
# service starts. Do not hardcode gpiochipN: find the chip that owns the
# "MIC_EN" line, and wait for it.

GPIO=/usr/bin/gpioset
GPIOINFO=/usr/bin/gpioinfo

find_chip() {
    "$GPIOINFO" 2>/dev/null | awk '
        /^gpiochip[0-9]+/ { c = $1; sub(":", "", c) }
        /"MIC_EN"/        { print c; exit }
    '
}

CHIP=""
i=0
while [ "$i" -lt 200 ]; do
    CHIP=$(find_chip)
    [ -n "$CHIP" ] && break
    i=$((i + 1))
    sleep 0.1
done

if [ -z "$CHIP" ]; then
    echo "cpq-audio-gpio: MIC_EN line not found (m5io-hub-gpio not registered?)" >&2
    exit 1
fi

echo "cpq-audio-gpio: using $CHIP"
"$GPIO" -t0 -c "$CHIP" MIC_EN=1 || exit 1
"$GPIO" -t0 -c "$CHIP" AMP_EN=1 || exit 1
# US CTIA headset: U22 SEL = 1.  For OMTP, change this to 0.
"$GPIO" -t0 -c "$CHIP" MIC_SW=1 || true

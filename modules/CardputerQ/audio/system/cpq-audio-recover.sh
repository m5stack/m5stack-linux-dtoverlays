#!/bin/sh
# SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
#
# SPDX-License-Identifier: MIT

# Boot-time recovery for the CardputerQ ALSA/UCM card.
#
# WirePlumber occasionally fails its initial ACP UCM profile probe on this
# board: the card ends up with the "off" profile and PipeWire only offers the
# auto_null "Dummy Output" sink (the "Found UCM profiles" failure mode).  A
# WirePlumber restart re-probes the card and brings Speaker/DMIC back.
#
# This helper is started once at boot by cpq-audio-recover.service.  It waits
# for the user session, checks whether any onboard platform-sound node exists,
# and restarts WirePlumber (up to three times) only when none appeared.  On a
# normal boot it just observes the nodes and exits.

set -u

APP_UID="${CPQ_AUDIO_UID:-1000}"
APP_USER="$(getent passwd "$APP_UID" | cut -d: -f1 || true)"
[ -n "$APP_USER" ] || exit 0

RUNTIME="/run/user/$APP_UID"
BUS="$RUNTIME/bus"
PIPEWIRE_SOCKET="$RUNTIME/pipewire-0"

as_user() {
    runuser -u "$APP_USER" -- env \
        XDG_RUNTIME_DIR="$RUNTIME" \
        DBUS_SESSION_BUS_ADDRESS="unix:path=$BUS" \
        "$@"
}

# The user session starts a few seconds after multi-user.target; linger keeps
# it around.  Wait for its bus and PipeWire before looking at the card.
i=0
while [ "$i" -lt 120 ]; do
    [ -S "$BUS" ] && [ -S "$PIPEWIRE_SOCKET" ] && break
    i=$((i + 1))
    sleep 0.5
done
if [ ! -S "$BUS" ] || [ ! -S "$PIPEWIRE_SOCKET" ]; then
    echo "cpq-audio-recover: user session/PipeWire not ready; skipping" >&2
    exit 0
fi

# Wait for the onboard sound card to be probed.
i=0
while [ "$i" -lt 40 ] && [ ! -e /proc/asound/card0 ]; do
    i=$((i + 1))
    sleep 0.5
done
if [ ! -e /proc/asound/card0 ]; then
    echo "cpq-audio-recover: no onboard sound card; skipping" >&2
    exit 0
fi

has_nodes() {
    as_user pw-dump 2>/dev/null |
        grep -qE '"node.name": "alsa_(output|input)\.platform-sound\.'
}

wait_nodes() {
    n=0
    while [ "$n" -lt "$1" ]; do
        has_nodes && return 0
        n=$((n + 1))
        sleep 0.5
    done
    return 1
}

# Give WirePlumber its normal boot probe time (about 10 s).
if wait_nodes 20; then
    echo "cpq-audio-recover: platform-sound nodes present"
    exit 0
fi

attempt=1
while [ "$attempt" -le 3 ]; do
    echo "cpq-audio-recover: no platform-sound nodes; restarting WirePlumber (attempt $attempt)" >&2
    as_user systemctl --user restart wireplumber >/dev/null 2>&1 || true
    if wait_nodes 20; then
        echo "cpq-audio-recover: recovered after WirePlumber restart"
        exit 0
    fi
    attempt=$((attempt + 1))
done

echo "cpq-audio-recover: platform-sound nodes still missing; leaving audio as-is" >&2
exit 0

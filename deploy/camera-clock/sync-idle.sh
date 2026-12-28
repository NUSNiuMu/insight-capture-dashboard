#!/bin/bash
# Firmware and systemd share the same idle-only calibration path.
set -eu
root=/opt/insight-capture-clock
mkdir -p /run/insight-capture-clock
exec 9>/run/insight-capture-clock/sync.lock
flock 9
exec /usr/bin/python3 "$root/clock.py"

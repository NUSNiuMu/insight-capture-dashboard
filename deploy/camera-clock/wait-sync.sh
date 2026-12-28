#!/bin/bash
# S99all_run starts after the one-shot service. Do not set the clock again.
set -eu
test -s /run/insight-capture-clock/calibrated-peer &&
    grep -qx 1 /etc/init.d/looper/setting/is_time_sync ||
    { echo 'USB clock calibration failed. Check insight-capture-clock.service.' >&2; exit 1; }

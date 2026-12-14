#!/usr/bin/env bash
# Activate a device profile and reload its services; --no-start prepares an offline installation.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(dirname "$SCRIPT_DIR")"
DEVICES_DIR="${ROOT_DIR}/config/devices"

device="${1:?usage: $0 <device-name> (available: $(ls "$DEVICES_DIR" 2>/dev/null | tr '\n' ' '))}"
profile_dir="${DEVICES_DIR}/${device}"
no_start=false
if [[ "${2:-}" == --no-start && $# == 2 ]]; then
    no_start=true
elif (( $# != 1 )); then
    echo "Usage: $0 <device-name> [--no-start]" >&2
    exit 1
fi

if [[ ! -d "$profile_dir" ]]; then
    echo "no such device profile: '${device}' (available: $(ls "$DEVICES_DIR" | tr '\n' ' '))" >&2
    exit 1
fi

log() { echo "$*"; }
source "${ROOT_DIR}/deploy/device_services.sh"
cd "${ROOT_DIR}"
lock_capture_changes
# A fresh build tree has no live configuration and needs no Docker daemon.
# An installed project must still protect an active capture with --no-start.
if ! "$no_start" || [[ -f config/cameras.json && ( -f docker-compose.yml || -f docker-compose.yaml || -f compose.yml || -f compose.yaml ) ]]; then
    load_dashboard_port
    require_capture_idle
fi
switch_camera_profile "$profile_dir/cameras.json" "$device" "$profile_dir/runtime.json" "$no_start"
echo "selected device profile: ${device}"
if ! "$no_start"; then
    echo "device services ready; phone page: http://<jetson-ip>:${PORT}/mobile"
fi

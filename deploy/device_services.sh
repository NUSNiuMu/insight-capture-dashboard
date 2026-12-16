#!/usr/bin/env bash
# Shared service selection for source and image deployments.

load_device_services() {
    local settings
    settings="$(python3 - "${1:-${ROOT_DIR}/config/cameras.json}" <<'PY'
import json, sys
with open(sys.argv[1]) as stream:
    config = json.load(stream)
domain = int(config["ros_domain_id"])
print(domain)
if config.get("ros_transport", {}).get("camera_usb_only") or any(
    c.get("enabled", True) and int(c.get("ros_domain_id", domain)) != domain
    for c in config["cameras"]
):
    print("device-domain-relay")
if config.get("egohalo_rectification"):
    print("egohalo-stereo-rectifier")
if config.get("recording_h264", {}).get("input_topics"):
    print("recording-h264-encoder")
if any(c.get("enabled", True) and c.get("local_uvc") for c in config["cameras"]):
    print("uvc-wrist-inputs")
PY
)" || return
    local values
    mapfile -t values <<< "${settings}"
    export ROS_DOMAIN_ID="${values[0]}"
    optional_device_services=(device-domain-relay egohalo-stereo-rectifier recording-h264-encoder uvc-wrist-inputs)
    selected_device_services=("${values[@]:1}")
    capture_services=(insight-dashboard "${selected_device_services[@]}")
    localization_services=(superglue-inference insight9-sparse-mapper insight3-global-localizer)
    device_services=("${capture_services[@]}" "${localization_services[@]}")
}

# Hold the same inode as the recorder across the idle check and every service change.
lock_capture_changes() {
    local lock="$ROOT_DIR/config/.capture-upgrade.lock"
    if [[ ! -e "$lock" ]]; then
        (umask 022; set -o noclobber; : > "$lock") 2>/dev/null || [[ -e "$lock" ]] || return 1
    fi
    [[ -f "$lock" && ! -L "$lock" ]] || { echo "Invalid recording lock: $lock" >&2; return 1; }
    exec {capture_lock_fd}<"$lock" || return
    flock -n -x "$capture_lock_fd" || {
        echo 'Capture start or another configuration change is active.' >&2
        return 1
    }
}

load_dashboard_port() {
    # Read the effective service value, including overrides applied after .env.
    PORT="$(docker compose config --format json | python3 -c '
import json, sys
service = json.load(sys.stdin)["services"]["insight-dashboard"]
print(service.get("environment", {}).get("DASHBOARD_PORT", 8765))
')" || return
    if [[ ! "$PORT" =~ ^[0-9]{1,5}$ ]] || (( 10#$PORT < 1 || 10#$PORT > 65535 )); then
        echo "Invalid DASHBOARD_PORT: $PORT" >&2
        return 1
    fi
}

read_capture_state() {
    local running response active_port
    capture_busy=false
    running="$(docker compose ps --status running --services insight-dashboard)" || return
    [[ -n "${running}" ]] || return 0
    # A just-edited .env can differ from the backend still serving the current capture.
    active_port="$(docker inspect --format '{{range .Config.Env}}{{println .}}{{end}}' insight-dashboard 2>/dev/null \
        | sed -n 's/^DASHBOARD_PORT=//p' || true)"
    [[ "$active_port" =~ ^[0-9]{1,5}$ ]] || active_port="$PORT"
    response="$(curl --noproxy '*' -fsS --max-time 15 "http://localhost:${active_port}/api/mobile/status")" || return
    capture_busy="$(python3 -c '
import json, sys
s = json.load(sys.stdin)
busy = s["recording"] or s["state"] in {"starting", "recording", "saving", "playback"}
busy = busy or (s.get("operation") or {}).get("state") == "running"
print("true" if busy else "false")
' <<< "${response}")"
}

require_capture_idle() {
    read_capture_state || return
    if [[ "${capture_busy}" == true ]]; then
        echo "ERROR: recording or saving is in progress; finish it before changing services." >&2
        return 1
    fi
}

compose_environment_value() {
    local name="$1"
    awk -v name="${name}" '
        index($0, name "=") == 1 {
            print substr($0, length(name) + 2)
            exit
        }
    ' <<< "${compose_environment}"
}

prepare_recording_bind_source() {
    local configured_source required_source mounted_source mounted_device fallback_source reason compose_environment
    # Preserve the existing visible USB/NVMe storage policy at every entry point.
    compose_environment="$(docker compose config --environment)" || return
    unset INSIGHT_ROSBAG_DEVICE_ID
    configured_source="$(compose_environment_value INSIGHT_ROSBAG_HOST_DIR)"
    required_source="$(compose_environment_value INSIGHT_ROSBAG_REQUIRED_SOURCE)"
    [[ -n "${configured_source}" ]] || return 0
    reason=""
    if [[ -n "${required_source}" && ! -e "${required_source}" ]]; then
        reason="required source ${required_source} is absent"
    elif [[ ! -d "${configured_source}" ]]; then
        reason="configured path ${configured_source} is unavailable"
    elif [[ -n "${required_source}" ]]; then
        mounted_source="$(timeout 3 findmnt -no SOURCE --target "${configured_source}" 2>/dev/null || true)"
        mounted_device="${mounted_source%%\[*}"
        if [[ "$mounted_device" != "$required_source" && ! "$mounted_device" -ef "$required_source" ]]; then
            reason="required source ${required_source} does not match ${mounted_source:-an unmounted path}"
        elif [[ -b "$required_source" ]]; then
            # The container sees the bind mount, but not the host's /dev/disk/by-uuid links.
            INSIGHT_ROSBAG_DEVICE_ID="$(stat -Lc %r -- "$required_source")" || return
            export INSIGHT_ROSBAG_DEVICE_ID
        fi
    fi
    [[ -n "${reason}" ]] || return 0
    fallback_source="${ROOT_DIR}/rosbags"
    mkdir -p "${fallback_source}"
    export INSIGHT_ROSBAG_HOST_DIR="${fallback_source}"
    log "WARNING: recording USB unavailable (${reason}); starting with NVMe fallback ${fallback_source}."
}

start_device_services() {
    load_device_services || return
    prepare_recording_bind_source || return
    local service inactive=()
    for service in "${optional_device_services[@]}"; do
        if [[ " ${selected_device_services[*]} " != *" ${service} "* ]]; then
            inactive+=("${service}")
        fi
    done
    if (( ${#inactive[@]} )); then
        docker compose stop "${inactive[@]}" || return
    fi
    # Explicit service names activate optional Compose services without a second profile switch.
    docker compose up -d --no-deps "${capture_services[@]}" || return
    if ! docker compose up -d "${localization_services[@]}"; then
        [[ ${1:-} != release ]] || return 1
        echo "WARNING: localization unavailable. Check docker compose logs and retry start. Raw capture still requires preflight." >&2
    fi
}

stop_device_services() {
    require_capture_idle || return
    load_device_services || return
    docker compose stop insight-dashboard insight3-global-localizer insight9-sparse-mapper \
        "${optional_device_services[@]}" superglue-inference
}

wait_for_backend_health() {
    local deadline=$(( $(date +%s) + 60 ))
    until curl --noproxy '*' -sf --max-time 3 "http://localhost:${PORT}/healthz" >/dev/null 2>&1; do
        if (( $(date +%s) > deadline )); then
            echo "ERROR: backend did not come up within 60s. Check: docker compose logs -f" >&2
            return 1
        fi
        sleep 1
    done
}

# The watcher supplies cameras only. Manual selection also publishes runtime.json.
# Both callers hold the exclusive capture lock across this transaction.
switch_camera_profile() (
    set -e
    local settings="$1" profile="$2" runtime="${3:-}" offline="${4:-false}"
    local config="$ROOT_DIR/config" stage file
    local files=(cameras.json)
    local readers=(insight-dashboard insight3-global-localizer insight9-sparse-mapper)
    load_device_services "$settings"
    readers+=("${optional_device_services[@]}")
    stage="$(mktemp -d "$config/.camera-profile-XXXXXX")"
    trap 'rm -rf -- "$stage"' EXIT
    mkdir "$stage/previous"
    install -m 0644 "$settings" "$stage/cameras.json"
    if [[ -n "$runtime" ]]; then
        python3 -m json.tool "$runtime" >/dev/null
        install -m 0644 "$runtime" "$stage/runtime.json"
        files+=(runtime.json)
    fi
    printf '%s\n' "$profile" > "$stage/.device"
    chmod 0644 "$stage/.device"
    for file in "${files[@]}" .device; do
        if [[ -e "$config/$file" || -L "$config/$file" ]]; then
            [[ -f "$config/$file" && ! -L "$config/$file" && -w "$config/$file" ]] || {
                echo "Cannot safely replace $config/$file. Check file permissions." >&2
                return 1
            }
            if [[ "$file" != .device ]]; then cp -p "$config/$file" "$stage/previous/$file"; fi
            chmod --reference="$config/$file" "$stage/$file"
            if (( EUID == 0 )); then chown --reference="$config/$file" "$stage/$file"; fi
        fi
    done
    if ! "$offline"; then
        prepare_recording_bind_source
    fi

    apply_profile() {
        if ! "$offline"; then docker compose stop "${readers[@]}" || return; fi
        for file in "${files[@]}"; do
            mv -fT "$stage/$file" "$config/$file" || return
        done
        if ! "$offline"; then
            start_device_services && wait_for_backend_health || return
        fi
        mv -fT "$stage/.device" "$config/.device"
    }

    if apply_profile; then return 0; fi
    log "Camera profile failed. Restoring previous configuration."
    if ! "$offline"; then docker compose stop "${readers[@]}" || true; fi
    # Retain the backups if restoring a file itself fails.
    trap 'echo "Restore incomplete. Previous configuration: $stage/previous" >&2' EXIT
    for file in "${files[@]}"; do
        [[ ! -e "$stage/$file" ]] || continue
        if [[ -f "$stage/previous/$file" ]]; then
            mv -fT "$stage/previous/$file" "$config/$file"
        else
            rm -f -- "$config/$file"
        fi
    done
    trap 'rm -rf -- "$stage"' EXIT
    if ! "$offline" && [[ -f "$config/cameras.json" ]]; then
        start_device_services && wait_for_backend_health
    fi
    return 1
)

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    set -euo pipefail
    ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
    log() { echo "$*"; }
    cd "${ROOT_DIR}"
    case "${1:-}" in
        start|stop)
            lock_capture_changes
            load_dashboard_port
            if [[ $1 == start ]]; then
                require_capture_idle
                start_device_services
                wait_for_backend_health
            else
                stop_device_services
            fi
            ;;
        switch) load_dashboard_port; switch_camera_profile "$2" "$3" ;;
        *) echo "Usage: $0 <start|stop>" >&2; exit 1 ;;
    esac
fi

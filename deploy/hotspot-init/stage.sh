#!/usr/bin/env bash
# Shared host-side files for the standalone and full offline packages.
stage_hotspot_payload() {
    local payload="$1" deploy_dir
    deploy_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
    mkdir -p "$payload/deploy" "$payload/insight_capture/runtime"
    cp -R "$deploy_dir/hotspot" "$payload/deploy/"
    cp "$deploy_dir"/{install_capture_hotspot.sh,install_network_services.py,offline/select_iptables_backend.sh} "$payload/deploy/"
    cp "$deploy_dir/../insight_capture/runtime/"{discovery,usb_fallback}.py "$payload/insight_capture/runtime/"
    cp "$deploy_dir/hotspot-init/"{setup,report,verify}.sh "$deploy_dir/hotspot-init/insight-hotspot-verify.service" "$payload/"
}

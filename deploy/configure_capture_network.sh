#!/usr/bin/env bash
# Upgrade the existing AP configuration without replacing the Wi-Fi driver.
set -euo pipefail
[[ $EUID == 0 ]] || { echo 'Run with sudo.' >&2; exit 1; }
for tool in nmcli iw wpa_cli dnsmasq iptables chronyc; do command -v "$tool" >/dev/null; done
[[ -f /etc/insight-capture-hotspot.conf ]]
nmcli connection show jetson-capture-hotspot >/dev/null
if [[ -z ${DASHBOARD_PORT:-} && -r /etc/default/insight-capture-network ]]; then
    export DASHBOARD_PORT=$(sed -n 's/^DASHBOARD_PORT=\([0-9]\+\)$/\1/p' /etc/default/insight-capture-network)
fi
# Do not accept a network change while the recorder state is unknown or busy.
curl -fsS --max-time 10 "http://127.0.0.1:${DASHBOARD_PORT:-8765}/api/mobile/status" | python3 -c '
import json,sys
s=json.load(sys.stdin)
assert not s["recording"] and s["state"] not in {"starting","saving"}, "Capture is busy"
'
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
backup=/var/lib/insight-capture-network/$(date +%Y%m%d-%H%M%S)
mkdir -p "$backup"
chmod 700 "$backup"
cp -a /etc/chrony /etc/NetworkManager/system-connections /etc/insight-capture-hotspot.conf "$backup/"
# The old AP owner must not compete for the same virtual interface/profile.
for unit in jetson-hotspot.service jetson-hotspot-dhcp.service insight-capture-hotspot.service; do
    if systemctl cat "$unit" >/dev/null 2>&1; then systemctl disable --now "$unit"; fi
done
nmcli connection down jetson-capture-hotspot 2>/dev/null || true
nmcli connection modify jetson-capture-hotspot connection.autoconnect no \
    ipv4.method manual ipv4.addresses 10.77.0.1/24 ipv4.gateway '' ipv4.dns '' \
    ipv4.never-default yes ipv6.method disabled
# The supervisor handles STA channel changes and offline startup itself.
rm -f /etc/NetworkManager/dispatcher.d/90-insight-hotspot
python3 "$here/install_network_services.py" --hotspot
printf 'Capture network configured. Backup: %s\nPhone: http://10.77.0.1\n' "$backup"

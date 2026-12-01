#!/usr/bin/env bash
set -euo pipefail
[[ $EUID == 0 ]] || { echo '请使用 sudo 运行安装包。' >&2; exit 1; }
[[ $(uname -m) == aarch64 ]] || { echo '此安装包用于 ARM64 Jetson Orin NX。' >&2; exit 1; }
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
target=${1:?请指定安装目录}
kernel="$(uname -r)"
bsp="$(dpkg-query -W -f='${Version}' nvidia-l4t-core)"
nvidia_packages=(nvidia-l4t-gstreamer nvidia-l4t-dla-compiler)
for package in "${nvidia_packages[@]}"; do
    if [[ "$(dpkg-query -W -f='${Version}' "$package" 2>/dev/null || true)" != "$bsp" &&
        ! -f "$here/offline-debs/${package}_${bsp}_arm64.deb" ]]; then
        printf '安装包缺少 L4T %s 对应的 %s。\n' "$bsp" "$package" >&2
        exit 1
    fi
done
bash "$here/setup.sh" --check
printf '安装目录 %s\n系统内核 %s\n' "$target" "$kernel"
echo '正在核对并安装离线宿主机依赖。'
bash "$here/deploy/select_iptables_backend.sh" >/dev/null
missing=()
while IFS= read -r name; do
    [[ $(dpkg-query -W -f='${db:Status-Status}' "$name" 2>/dev/null || true) == installed ]] || missing+=("$name")
done < "$here/HOST_PACKAGES"
for package in "${nvidia_packages[@]}"; do
    current_package="$(dpkg-query -W -f='${db:Status-Status}:${Version}' "$package" 2>/dev/null || true)"
    [[ "$current_package" == "installed:$bsp" ]] || missing+=("$package=$bsp")
done
if (( ${#missing[@]} )); then
    apt_state=$(mktemp -d)
    trap 'rm -rf "$apt_state"' EXIT
    mkdir -p "$apt_state/lists/partial" "$apt_state/archives/partial"
    printf 'deb [trusted=yes] file:%s ./\n' "$here/offline-debs" > "$apt_state/source.list"
    apt_options=(
        -o "Dir::Etc::sourcelist=$apt_state/source.list"
        -o 'Dir::Etc::sourceparts=-'
        -o "Dir::State::lists=$apt_state/lists"
        -o "Dir::Cache::archives=$apt_state/archives"
        -o 'Acquire::CompressionTypes::Order::=gz'
        -o 'Acquire::Languages=none'
        -o 'APT::Sandbox::User=root'
    )
    apt-get "${apt_options[@]}" update
    plan=$(LC_ALL=C apt-get "${apt_options[@]}" -s --no-install-recommends install "${missing[@]}")
    unexpected=$(awk '/^Remv / && $2 !~ /^systemd-timesyncd(:arm64)?$/ {print $2}' <<<"$plan")
    if [[ -n "$unexpected" ]]; then
        printf '离线依赖会移除额外系统包，请先检查：%s\n' "$unexpected" >&2
        exit 1
    fi
    # Acquire every archive through the bundled file repository before dpkg changes the host.
    apt-get "${apt_options[@]}" --download-only --no-install-recommends -y install "${missing[@]}"
    if DEBIAN_FRONTEND=noninteractive apt-get "${apt_options[@]}" --no-install-recommends -y install "${missing[@]}"; then
        :
    else
        apt_status=$?
        selected=$(bash "$here/deploy/select_iptables_backend.sh")
        [[ "$selected" == legacy ]] || exit "$apt_status"
        # iptables may have been unpacked before Docker's post-install failed.
        DEBIAN_FRONTEND=noninteractive apt-get "${apt_options[@]}" --no-install-recommends -y install "${missing[@]}"
    fi
    rm -rf "$apt_state"; trap - EXIT
fi
bash "$here/deploy/select_iptables_backend.sh" >/dev/null
echo '正在检查宿主机的 Qt 媒体插件。'
for element in nvjpegenc nvjpegdec nvvidconv nvv4l2h264enc nvv4l2decoder h264parse webrtcbin nicesrc nicesink; do
    if ! gst-inspect-1.0 "$element" >/dev/null; then
        printf '宿主机媒体插件不可用：%s\n' "$element" >&2
        exit 1
    fi
done
systemctl enable --now docker.service
if ! docker info --format '{{json .Runtimes}}' | python3 -c 'import json,sys;sys.exit("nvidia" not in json.load(sys.stdin))'; then
    nvidia-ctk runtime configure --runtime=docker
    systemctl restart docker.service
fi
owner=${SUDO_USER:-root}
if [[ $owner != root ]]; then usermod -aG docker "$owner"; fi
mkdir -p "$target"
cores=$(nproc)
if (( cores < 6 )) && [[ ! -e "$target/docker-compose.override.yml" && ! -e "$target/docker-compose.override.yaml" && ! -e "$target/compose.override.yml" && ! -e "$target/compose.override.yaml" ]]; then
    quota=$(python3 -c 'import sys;print(max(.8,int(sys.argv[1])-.2))' "$cores")
    printf "services:\n  insight-dashboard:\n    deploy:\n      resources:\n        limits:\n          cpus: '%s'\n" "$quota" > "$target/docker-compose.override.yml"
fi

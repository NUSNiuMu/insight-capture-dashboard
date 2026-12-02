#!/usr/bin/env bash
# Self-extracting offline Release; build_release.sh appends the payload.
set -euo pipefail

if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
    echo "用法：sudo bash $0 /安装目录（首次安装与升级）"
    exit 0
fi

[[ $# == 1 ]] || { echo "用法：sudo bash $0 /安装目录" >&2; exit 2; }
[[ $EUID == 0 && $(uname -m) == aarch64 ]] ||
    { echo '请在 ARM64 Jetson 上使用 sudo 运行。' >&2; exit 1; }
install_dir="$1"
if [[ ! -d "$install_dir" ]]; then
    install -d -o "${SUDO_UID:-0}" -g "${SUDO_GID:-0}" -- "$install_dir"
fi
install_dir="$(cd "${install_dir}" && pwd)"
payload_dir="$(mktemp -d)"
trap 'rm -rf "${payload_dir}"' EXIT
payload_line="$(awk '/^__INSIGHT_PAYLOAD__$/{print NR+1; exit}' "$0")"
tail -n +"${payload_line}" "$0" | tar --no-same-owner --no-overwrite-dir --touch -xz -C "${payload_dir}"
(cd "${payload_dir}" && sha256sum -c SHA256SUMS)
INSIGHT_RELEASE_INSTALLER="$(realpath "$0")" bash "${payload_dir}/update.sh" --install-dir "${install_dir}" "${payload_dir}/images.tar"
exit 0
__INSIGHT_PAYLOAD__

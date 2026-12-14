#!/usr/bin/env bash
# Run the original v2.2.12 updater with the Jetson's existing Ubuntu Docker.
set -euo pipefail

die() { printf '升级未执行：%s\n' "$*" >&2; exit 1; }
[[ $# == 1 && -d "$1/config" ]] || die "请指定原安装目录。用法：sudo bash $0 /原安装目录"
[[ $EUID == 0 && $(uname -m) == aarch64 ]] || die '请在 ARM64 Jetson 上使用 sudo 运行补丁。'
target=$(realpath -- "$1")
archive="$(cd -- "$(dirname -- "$0")" && pwd)/insight-jetson-v2.2.12.run"
[[ -f "$archive" ]] || die '请将补丁与原版 insight-jetson-v2.2.12.run 放在同一目录。'

[[ $(dpkg-query -W -f='${db:Status-Status}' docker.io 2>/dev/null) == installed ]] ||
    die '本补丁仅用于已安装 Ubuntu docker.io 的设备。'
docker info >/dev/null || die '无法连接现有 Docker，请先检查 sudo docker info。'
skip='docker-ce|docker-ce-cli|containerd\.io'
if docker compose version >/dev/null 2>&1; then
    help=$(docker compose config --help) && [[ $help == *--environment* && $help == *--format* ]] ||
        die '当前 Docker Compose 缺少 config --environment 或 --format，请先更新 Compose 插件。'
    skip+='|docker-compose-plugin'
    echo '沿用现有 Docker 和 Compose。'
else
    echo '沿用现有 Docker，使用原包离线补装 Compose 插件。'
fi

echo '正在校验并解压 v2.2.12 原包，请保持采集空闲。'
sha256=770e23ba4dac511c0087f5dce184c1e9af68d5b98453c7c3f32520793c3fd027
sha256sum --status -c <<< "$sha256  $archive" || die '原包校验失败，请确认版本和文件完整性。'
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
line=$(awk '/^__INSIGHT_PAYLOAD__$/ {print NR+1; exit}' "$archive")
tail -n +"$line" "$archive" | tar --no-same-owner --no-overwrite-dir --touch -xz -C "$work"
(cd "$work" && sha256sum --quiet -c SHA256SUMS) || die '安装包内部文件校验失败。'

# Only change the temporary host requirements. Keep all updater and APT guards.
sed -Ei "/^($skip)$/d" "$work/HOST_PACKAGES"
INSIGHT_RELEASE_INSTALLER="$archive" bash "$work/update.sh" --install-dir "$target" "$work/images.tar"

#!/usr/bin/env bash
# 不重建镜像，把工作区里改过的代码拷进正在运行的 aruco-capture 容器，然后重启它。
# 用于连不上 Docker Hub、`up --build` 在 "load metadata for docker.io/library/ros:..."
# 失败的时候：镜像里的代码在 /app（页面文件也从 /app/insight_capture/aruco_capture 读），
# capture.json 一般由主机挂载。
#
# 拷进去的文件只在这个容器里：容器以后被重建（down/up、up --build）就回到镜像里的代码。
# 网络恢复后（`getent hosts registry-1.docker.io` 能解析）照常重建一次：
#   docker compose -f deploy/aruco/compose.yml up --build -d
#
# 在仓库根目录运行：
#   bash deploy/aruco/hot_update.sh                    # 默认：insight_capture/aruco_capture 下和容器里不一样的文件全拷
#   bash deploy/aruco/hot_update.sh capture.py app.py  # 只拷指定的（insight_capture/aruco_capture 下的文件名）
set -euo pipefail

COMPOSE=(docker compose -f deploy/aruco/compose.yml)
SERVICE=aruco-capture
CODE=insight_capture/aruco_capture
CONFIG=config/devices/x86-aruco/capture.json
URL=http://127.0.0.1:8770/api/status

if [ ! -f deploy/aruco/compose.yml ] || [ ! -d "$CODE" ]; then
    echo "请在仓库根目录（有 deploy/aruco/compose.yml 的目录）运行" >&2
    exit 1
fi
if [ -z "$("${COMPOSE[@]}" ps -q "$SERVICE" 2>/dev/null)" ]; then
    echo "容器没在运行，先用现有镜像启动（不构建）"
    "${COMPOSE[@]}" up -d --no-build "$SERVICE"
fi

THEIRS=$(mktemp)
trap 'rm -f "$THEIRS"' EXIT
# "<md5>  <file>" of the code files, here or in the container.
ours() { (cd "$CODE" && md5sum -- *.py *.js *.html *.css 2>/dev/null) || true; }
theirs() {
    "${COMPOSE[@]}" exec -T "$SERVICE" sh -c "cd /app/$CODE && md5sum -- *.py *.js *.html *.css 2>/dev/null" | tr -d '\r' || true
}
# Files here whose content the container does not have.
changed() {
    theirs > "$THEIRS"
    ours | awk -v theirs="$THEIRS" '
        BEGIN { while ((getline line < theirs) > 0) sum[substr(line, 35)] = substr(line, 1, 32) }
        sum[substr($0, 35)] != $1 { print substr($0, 35) }'
}

FILES=("$@")
if [ ${#FILES[@]} -eq 0 ]; then
    mapfile -t FILES < <(changed)
fi
for f in "${FILES[@]}"; do
    [ -f "$CODE/$f" ] || { echo "没有 $CODE/$f" >&2; exit 1; }
done

restart=0
for f in "${FILES[@]}"; do
    "${COMPOSE[@]}" cp "$CODE/$f" "$SERVICE:/app/$CODE/$f"
    echo "已拷入 $CODE/$f"
    restart=1
done

# capture.json：一般是从主机单文件挂载的，挂载点不能拷（unlinkat ... device or resource busy）。
# 挂的是文件本身（inode）：tar 解压换掉了主机上的文件，运行中的容器还挂着旧的那份，
# 重启时重新挂载才看到新的。不是挂载的（镜像里的副本）且内容不同就拷进去。
# shellcheck disable=SC2016  # $2 是 awk 的字段
if "${COMPOSE[@]}" exec -T "$SERVICE" cmp -s "/app/$CONFIG" - < "$CONFIG"; then
    echo "容器里的 $CONFIG 和本机一致"
elif "${COMPOSE[@]}" exec -T "$SERVICE" awk -v p="/app/$CONFIG" '$2 == p {m = 1} END {exit !m}' /proc/self/mounts; then
    echo "$CONFIG 是从主机挂载的，重启后重新挂上本机这份"
    restart=1
else
    "${COMPOSE[@]}" cp "$CONFIG" "$SERVICE:/app/$CONFIG"
    echo "已拷入 $CONFIG"
    restart=1
fi

if [ "$restart" = 0 ]; then
    echo "容器里的代码和配置已经和本机一致，不用重启"
    exit 0
fi
echo "重启 $SERVICE …"
"${COMPOSE[@]}" restart "$SERVICE"

if ! python3 - "$URL" <<'EOF'
import json, sys, time, urllib.request

opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))  # 不走代理
for _ in range(60):
    try:
        json.load(opener.open(sys.argv[1], timeout=2))
        break
    except Exception:
        time.sleep(1)
else:
    sys.exit(1)
print("页面已起来")
EOF
then
    echo "页面 60 秒内没起来，容器日志：" >&2
    "${COMPOSE[@]}" logs --tail=40 "$SERVICE" >&2
    exit 1
fi

left=$(changed)
if [ -n "$left" ]; then
    echo "注意：这些文件容器里仍和本机不同：$(echo "$left" | tr '\n' ' ')" >&2
else
    echo "容器里 $CODE 的 $(ours | wc -l) 个文件都和本机一致"
fi
if "${COMPOSE[@]}" exec -T "$SERVICE" cmp -s "/app/$CONFIG" - < "$CONFIG"; then
    echo "容器里的 $CONFIG 和本机一致"
else
    echo "注意：重启后容器里的 $CONFIG 仍和本机不同。用 docker compose -f deploy/aruco/compose.yml down 和 up -d --no-build 重建容器（重新挂载，代码回到镜像里的），再跑一次本脚本" >&2
fi
echo "完成。网络恢复后再执行一次：docker compose -f deploy/aruco/compose.yml up --build -d"

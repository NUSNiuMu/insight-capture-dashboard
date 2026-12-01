#!/usr/bin/env bash
# Runs on the RDK X5 as root; deploy_edge.sh copies it to ~/insight_edge and
# calls:  sudo bash ~/insight_edge/install_on_board.sh <user>
# Installs / updates the insight-edge service (edge_agent.py, autostart).
set -euo pipefail
USER_NAME="${1:?用法: install_on_board.sh <用户名>}"
HOME_DIR="$(getent passwd "$USER_NAME" | cut -d: -f6)"
DIR="$HOME_DIR/insight_edge"

echo "== 依赖"
if ! python3 -c "import serial" 2>/dev/null; then
  apt-get install -y python3-serial || pip3 install pyserial \
    || echo "警告：装不上 pyserial（板子需要能上网），编码器串口暂时不可用"
fi
# OpenCV encodes the Insight9 head frames to JPEG for recording.
if ! python3 -c "import cv2, numpy" 2>/dev/null; then
  apt-get install -y python3-opencv || pip3 install opencv-python-headless \
    || echo "警告：装不上 OpenCV（板子需要能上网），板子暂时不能录制"
fi
python3 -c "import cv2; print('OpenCV', cv2.__version__)" 2>/dev/null || true
mkdir -p "$HOME_DIR/aruco-capture" && chown "$USER_NAME:" "$HOME_DIR/aruco-capture"
echo "录制目录 $HOME_DIR/aruco-capture，剩余 $(df -h --output=avail "$HOME_DIR/aruco-capture" | tail -1 | tr -d ' ')"

echo "== 设备权限（video：相机，dialout：串口）"
usermod -aG video,dialout "$USER_NAME"

echo "== uvcvideo limitsize（4 路鱼眼共用一个 USB2.0 口，各占 1/3 等时带宽）"
PARAM=/sys/module/uvcvideo/parameters/limitsize
if [ -e "$PARAM" ] || modinfo -p uvcvideo 2>/dev/null | grep -q '^limitsize'; then
  echo "options uvcvideo limitsize=3" > /etc/modprobe.d/uvcvideo-limitsize.conf
  if [ -w "$PARAM" ] && [ "$(cat "$PARAM")" != 3 ]; then
    echo 3 > "$PARAM" || true
  fi
  echo "limitsize = $(cat "$PARAM" 2>/dev/null || echo '模块未加载，下次加载时生效')"
else
  echo "这个内核的 uvcvideo 没有 limitsize 参数，跳过"
fi

echo "== UDP 接收缓冲（Insight9 的大图经 DDS 分片传来，缓冲太小会整帧丢）"
echo "net.core.rmem_max = 33554432" > /etc/sysctl.d/60-insight-edge.conf
sysctl -q -p /etc/sysctl.d/60-insight-edge.conf || true

echo "== 关掉会干扰采集的服务"
# ModemManager probes every new ttyACM port (the ESP32 encoders) with AT
# commands; EgoHalo is an unused stack that keeps restarting.
systemctl disable --now ModemManager 2>/dev/null || true
# Unit files (templates like egohalo-encoder@.service can only be disabled),
# then every loaded unit, template instances included, disabled and stopped.
for unit in $(systemctl list-unit-files 'egohalo*' --no-legend 2>/dev/null | awk '{print $1}'); do
  systemctl disable "$unit" >/dev/null 2>&1 || true
done
for unit in $(systemctl list-units 'egohalo*' --all --plain --no-legend 2>/dev/null | awk '{print $1}'); do
  systemctl disable --now "$unit" >/dev/null 2>&1 || true
done
if systemctl list-units 'egohalo*' --state=active --plain --no-legend 2>/dev/null | grep .; then
  echo "警告：上面的 EgoHalo 服务仍在运行"
else
  echo "EgoHalo 已全部停用"
fi

echo "== insight-edge 服务"
sed -e "s#@USER@#$USER_NAME#g" -e "s#@HOME@#$HOME_DIR#g" \
  "$DIR/insight-edge.service" > /etc/systemd/system/insight-edge.service
systemctl daemon-reload
systemctl enable insight-edge >/dev/null
systemctl stop insight-edge 2>/dev/null || true
# A copy started by hand (the earlier insight_edge.py, or edge_agent.py)
# would hold port 8765.
pkill -f 'insight_edge\.py|edge_agent\.py' || true
sleep 1
systemctl start insight-edge
sleep 3
systemctl --no-pager --lines=15 status insight-edge || true

#!/bin/bash
# after_flash.sh —— 板子刷完系统后的检查（在板子上运行）：系统版本、ROS 2（tros）、Python 的 OpenCV、
# Insight9 的 USB 网卡和地址。Insight9 网卡还没有地址时，按它的 MAC 推出网段
# （02:00:00:00:0a:01 → 169.254.10.x），建 NetworkManager 连接 ego-insight-usb，板子用 .2（采集端默认只在
# 169.254.10.2 上收发 ROS 2），开机自动生效；已经有地址就不动。
# 用法（笔记本上，仓库根目录；会问两次板子密码，sudo 再问一次）：
#   scp deploy/rdk_x5/after_flash.sh sunrise@192.168.127.10:/tmp/ && ssh -t sunrise@192.168.127.10 bash /tmp/after_flash.sh

echo "== 系统 =="
# shellcheck disable=SC1091
. /etc/os-release && echo "  $PRETTY_NAME，内核 $(uname -r)"
for f in /etc/version /etc/*_version; do
    [ -f "$f" ] && echo "  $f：$(head -1 "$f")"
done
echo "  eth0：$(ip -br -4 addr show eth0 2>/dev/null | awk '{print $3}')"
echo "  剩余空间：$(df -h --output=avail "$HOME" | tail -1 | tr -d ' ')"

echo "== ROS 2（tros）和 OpenCV =="
if [ -f /opt/tros/humble/setup.bash ]; then
    echo "  有 /opt/tros/humble"
else
    echo "  ！没有 /opt/tros/humble：采集端订阅 Insight9 要用 ROS 2，系统里得装上"
fi
python3 -c 'import cv2; print("  Python OpenCV", cv2.__version__)' 2>/dev/null \
    || echo "  ！Python 里没有 OpenCV（cv2）：头部图像编码要用"

echo "== Insight9 的 USB 网卡 =="
IFC="" MAC=""
for dev in /sys/class/net/*; do
    case "$(cat "$dev/address" 2>/dev/null)" in
        02:00:00:00:*) IFC=$(basename "$dev"); MAC=$(cat "$dev/address") ;;
    esac
done
if [ -z "$IFC" ]; then
    echo "  ！没找到（MAC 以 02:00:00:00 开头的网卡）：Insight9 的 USB 线和外接电源插好，等 30 秒再运行"
    exit 0
fi
SEG=$((16#$(echo "$MAC" | cut -d: -f5)))
ADDR=$(ip -o -4 addr show dev "$IFC" | awk '{print $4}' | head -1)
echo "  $IFC（$MAC，Insight9 在 169.254.$SEG.1）：IPv4 ${ADDR:-无}"
if [[ "$ADDR" != 169.254.$SEG.* ]]; then
    echo "  给 $IFC 配 169.254.$SEG.2/24（NetworkManager 连接 ego-insight-usb，开机自动生效）"
    if nmcli -t -f NAME connection show | grep -qx ego-insight-usb; then
        sudo nmcli connection modify ego-insight-usb connection.interface-name "$IFC" \
            ipv4.method manual ipv4.addresses "169.254.$SEG.2/24" ipv6.method disabled connection.autoconnect yes
    else
        sudo nmcli connection add type ethernet ifname "$IFC" con-name ego-insight-usb \
            ipv4.method manual ipv4.addresses "169.254.$SEG.2/24" ipv6.method disabled connection.autoconnect yes
    fi
    sudo nmcli connection up ego-insight-usb >/dev/null && sleep 2
    echo "  现在：$(ip -o -4 addr show dev "$IFC" | awk '{print $4}' | head -1)"
fi
if ping -c 2 -W 1 "169.254.$SEG.1" >/dev/null 2>&1; then
    echo "  ping Insight9（169.254.$SEG.1）：通"
else
    echo "  ！ping 不通 Insight9（169.254.$SEG.1）"
fi

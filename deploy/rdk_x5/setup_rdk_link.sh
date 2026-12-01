#!/bin/bash
# setup_rdk_link.sh -- 在笔记本的 Ubuntu 上，给有线网口配固定 IP 192.168.127.100/24，和板子（192.168.127.10）直连
#   · 用 NetworkManager 建一个叫 rdk-x5 的连接，重启后自动生效
#   · 不设网关、不抢默认路由，上网照样走 WiFi
# 用法: bash deploy/rdk_x5/setup_rdk_link.sh            自动找有线网口
#       bash deploy/rdk_x5/setup_rdk_link.sh enp4s0     手动指定网口名

BOARD=192.168.127.10
ADDR=192.168.127.100/24
NAME=rdk-x5

echo "== [1] 有线网卡 =="
lspci -nnk 2>/dev/null | grep -iA3 "ethernet" | grep -iE "ethernet|driver in use"
nmcli -t -f DEVICE,TYPE,STATE,CONNECTION device status | grep ":ethernet:" || echo "  NetworkManager 里没有任何有线网卡"
IFACE=${1:-$(nmcli -t -f DEVICE,TYPE device status | awk -F: '$2 == "ethernet" { print $1; exit }')}
if [ -z "$IFACE" ]; then
  echo "找不到有线网口。下面是所有网口："
  ip -br link
  exit 1
fi
echo "  使用网口: $IFACE   链路: $( [ "$(cat /sys/class/net/"$IFACE"/carrier 2>/dev/null)" = 1 ] \
  && echo "已接通 $(cat /sys/class/net/"$IFACE"/speed 2>/dev/null) Mb/s" || echo "没有链路（网线没插好 / 板子没上电）")"

echo "== [2] 配置固定 IP $ADDR =="
if nmcli -t -f NAME connection show | grep -qx "$NAME"; then
  sudo nmcli connection modify "$NAME" connection.interface-name "$IFACE" \
    ipv4.method manual ipv4.addresses "$ADDR" ipv4.gateway "" ipv4.never-default yes \
    ipv6.method disabled connection.autoconnect yes connection.autoconnect-priority 100
else
  sudo nmcli connection add type ethernet ifname "$IFACE" con-name "$NAME" \
    ipv4.method manual ipv4.addresses "$ADDR" ipv4.never-default yes \
    ipv6.method disabled connection.autoconnect yes connection.autoconnect-priority 100
fi
sudo nmcli connection up "$NAME"
sleep 2

echo "== [3] 结果 =="
ip -br addr show "$IFACE"
ip route get "$BOARD"
ping -c 3 -W 1 "$BOARD"

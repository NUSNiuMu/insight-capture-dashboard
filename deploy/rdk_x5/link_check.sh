#!/bin/bash
# link_check.sh —— 查笔记本和 RDK 板子之间的网线链路为什么慢（在笔记本上运行，约 30 秒；工作台照常开着）
#   [1] 笔记本这边：去板子走哪个网口、协商的速率和双工、是不是 USB 转网口、收发错误
#   [2] 板子那边：网口的速率和双工、收发错误、实时数据连接的发送状态、负载
#   [3] ping 往返时间
#   [4] 工作台和板子之间的 TCP 连接：往返时间、重传
#   [5] 实测带宽：板子往笔记本灌 5 秒数据（和工作台的数据流同时跑，测到的是还剩多少带宽）
#   [6] 工作台看到的板子：延迟、链路 MB/s、积压、丢帧；笔记本 CPU 占用前几名
# 用法（在笔记本上）：
#   bash deploy/rdk_x5/link_check.sh 2>&1 | tee link_check.log    （在仓库根目录）

BOARD=${BOARD:-sunrise@192.168.127.10}
IP=${BOARD#*@}
problem() { echo "  【问题】$*"; }

echo "== [1] 笔记本这边"
ip -o -4 addr show | awk '$4 ~ /^192\.168\.127\./ {print "  " $2 "：" $4}'
IFC=$(ip route get "$IP" 2>/dev/null | sed -n 's/.* dev \([^ ]*\).*/\1/p' | head -1)
echo "  去 $IP 走网口：${IFC:-找不到路由}"
if [ -n "$IFC" ] && [ -d "/sys/class/net/$IFC" ]; then
  N=/sys/class/net/$IFC
  speed=$(cat "$N/speed" 2>/dev/null)
  duplex=$(cat "$N/duplex" 2>/dev/null)
  echo "  速率 ${speed:-?} Mb/s，双工 ${duplex:-?}，MTU $(cat "$N/mtu")，驱动 $(basename "$(readlink -f "$N/device/driver" 2>/dev/null)")"
  [ -n "$speed" ] && [ "$speed" -gt 0 ] 2>/dev/null && [ "$speed" -lt 1000 ] && problem "笔记本网口只协商到 $speed Mb/s（应为 1000）"
  [ "$duplex" = half ] && problem "笔记本网口是半双工（应为全双工 full）"
  dev=$(readlink -f "$N/device" 2>/dev/null)
  case $dev in
    *usb*)
      d=$dev
      while [ "$d" != / ] && [ ! -f "$d/speed" ]; do d=$(dirname "$d"); done
      if [ -f "$d/speed" ]; then
        usb=$(cat "$d/speed")
        echo "  这是 USB 转网口：$(cat "$d/manufacturer" 2>/dev/null) $(cat "$d/product" 2>/dev/null)，插在 USB ${usb} Mb/s 的口上"
        [ "$usb" -lt 5000 ] 2>/dev/null && problem "USB 转网口插在 USB2.0（${usb} Mb/s）上，最多约 30 MB/s；换到 USB3 口"
      fi
      ;;
  esac
  ip -s link show dev "$IFC" | sed -n '3,6p' | sed 's/^/  /'
  if command -v ethtool >/dev/null; then
    ethtool "$IFC" 2>/dev/null | grep -E "Speed|Duplex|Auto-negotiation|Link partner advertised link modes" -A1 | grep -v "^--" | sed 's/^/  /' | head -8
    ethtool -S "$IFC" 2>/dev/null | grep -iE "err|coll|crc|drop|miss|fifo" | grep -vE ":[[:space:]]*0$" | head -12 | sed 's/^/  非零计数 /'
  fi
fi

echo "== [2] 板子那边"
ssh -o ConnectTimeout=5 "$BOARD" bash -s <<'EOF'
IFC=$(ip -o -4 addr show | awk '$4 ~ /^192\.168\.127\./ {print $2; exit}')
IFC=${IFC:-eth0}
N=/sys/class/net/$IFC
speed=$(cat "$N/speed" 2>/dev/null); duplex=$(cat "$N/duplex" 2>/dev/null)
echo "  板子网口 $IFC：速率 ${speed:-?} Mb/s，双工 ${duplex:-?}，MTU $(cat "$N/mtu")"
[ -n "$speed" ] && [ "$speed" -gt 0 ] 2>/dev/null && [ "$speed" -lt 1000 ] && echo "  【问题】板子网口只协商到 $speed Mb/s（应为 1000）"
[ "$duplex" = half ] && echo "  【问题】板子网口是半双工（应为全双工 full）"
ip -s link show dev "$IFC" | sed -n '3,6p' | sed 's/^/  /'
command -v ethtool >/dev/null && ethtool -S "$IFC" 2>/dev/null | grep -iE "err|coll|crc|drop|miss" | grep -vE ":[[:space:]]*0$" | head -10 | sed 's/^/  非零计数 /'
echo "  -- 实时数据连接（板子 8765 端口）的发送状态"
ss -tin "sport = :8765" 2>/dev/null | sed 's/^/  /' | head -6
echo "  -- 板子负载"
uptime | sed 's/^/  /'
top -b -n 1 -o %CPU 2>/dev/null | sed -n '7,11p' | sed 's/^/  /'
EOF

echo "== [3] ping"
ping -c 10 -i 0.2 -W 1 "$IP" | tail -2 | sed 's/^/  /'

echo "== [4] 工作台和板子之间的 TCP 连接（笔记本这边）"
ss -tin dst "$IP" 2>/dev/null | sed 's/^/  /' | head -10

echo "== [5] 实测带宽（板子 → 笔记本，5 秒）"
SENT=$(mktemp)
ssh -o ConnectTimeout=5 "$BOARD" python3 - > "$SENT" 2>&1 <<'EOF' &
import socket, time
server = socket.socket()
server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
server.bind(("0.0.0.0", 5299))
server.listen(1)
server.settimeout(20)
conn, _ = server.accept()
block, sent, end = bytes(1 << 20), 0, time.monotonic() + 5
while time.monotonic() < end:
    conn.sendall(block)
    sent += len(block)
conn.close()
print("  板子发出 %.0f MB" % (sent / 1e6))
EOF
sleep 2
python3 - "$IP" <<'EOF'
import socket, sys, time
try:
    conn = socket.create_connection((sys.argv[1], 5299), timeout=10)
except OSError as exc:
    print("  连不上板子的测速端口 5299：%s" % exc)
    sys.exit(0)
got, start = 0, time.monotonic()
while True:
    data = conn.recv(1 << 20)
    if not data:
        break
    got += len(data)
seconds = time.monotonic() - start
rate = got / seconds / 1e6
print("  实测 %.1f MB/s（%.0f Mb/s）：%.1f 秒收到 %.0f MB" % (rate, rate * 8, seconds, got / 1e6))
if rate < 20:
    print("  【问题】带宽太低：千兆网线应有 100 MB/s 上下（工作台同时在用，也应在 50 MB/s 以上）；"
          "板子推给工作台的数据约 15～25 MB/s，录制拷贝也全靠这根线")
EOF
wait
cat "$SENT"
rm -f "$SENT"

echo "== [6] 工作台看到的板子（两次，间隔 5 秒）"
python3 - <<'EOF'
import json, time, urllib.request
opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
for i in range(2):
    try:
        status = json.load(opener.open("http://127.0.0.1:8770/api/status", timeout=5))
    except Exception as exc:
        print("  读不到工作台状态（http://127.0.0.1:8770）：%s" % exc)
        break
    edge = status.get("edge") or {}
    keys = ("connected", "latency_ms", "sent_mb_s", "link", "queue_mb", "dropped", "cpu_percent")
    print("  " + json.dumps({k: edge.get(k) for k in keys}, ensure_ascii=False))
    print("  各路帧率：" + json.dumps(status.get("source_rates_hz"), ensure_ascii=False))
    if i == 0:
        time.sleep(5)
EOF
echo "  -- 笔记本 CPU 占用前几名"
top -b -n 1 -o %CPU 2>/dev/null | sed -n '7,12p' | sed 's/^/  /'

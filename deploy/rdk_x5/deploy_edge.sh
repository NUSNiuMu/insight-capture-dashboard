#!/usr/bin/env bash
# Deploys the RDK X5 capture agent (edge_agent.py and the modules it runs with:
# camera_frames.py, rgb_pick.py, v4l2_reader.py, ros_side.py, devices.py, encoder_line.py, plus edge_ctl.py to control
# recording on the board) and installs it as the autostarting insight-edge
# service. Recordings on the board (~/aruco-capture) are left alone.
# Run on the capture host, from the repository root:
#     bash deploy/rdk_x5/deploy_edge.sh [sunrise@192.168.127.10]
# The first run installs this host's ssh key on the board (board password
# once); sudo on the board asks for it again. Run again after changing any of
# those files.
set -euo pipefail
BOARD="${1:-sunrise@192.168.127.10}"
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
SRC="$ROOT/insight_capture/aruco_capture"

if [ ! -f ~/.ssh/id_ed25519.pub ] && [ ! -f ~/.ssh/id_rsa.pub ]; then
  ssh-keygen -t ed25519 -N "" -f ~/.ssh/id_ed25519
fi
ssh -o BatchMode=yes -o ConnectTimeout=5 "$BOARD" true 2>/dev/null || ssh-copy-id "$BOARD"

ssh "$BOARD" 'mkdir -p ~/insight_edge'
scp "$SRC/edge_agent.py" "$SRC/camera_frames.py" "$SRC/rgb_pick.py" "$SRC/v4l2_reader.py" "$SRC/ros_side.py" "$SRC/devices.py" "$SRC/encoder_line.py" "$SRC/edge_ctl.py" \
  "$ROOT/deploy/rdk_x5/insight-edge.service" "$ROOT/deploy/rdk_x5/install_on_board.sh" \
  "$BOARD:insight_edge/"
ssh -t "$BOARD" 'sudo bash ~/insight_edge/install_on_board.sh "$USER"'
echo "完成。板子日志：ssh -t $BOARD sudo journalctl -u insight-edge -f"
echo "板子上控制录制：ssh $BOARD python3 insight_edge/edge_ctl.py status|start|stop|list|prune"

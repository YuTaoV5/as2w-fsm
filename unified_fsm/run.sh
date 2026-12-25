#!/usr/bin/env bash
# AS2-W 合一模型 FSM（F160 原生环境独立版）启动脚本
#   ./run.sh                                             图形界面（自动找显示器）
#   ./run.sh --headless --script "F160WALK:4.4,FACTORY_STAND:2.6"
#   ./run.sh --headless --lane native4 --cmd 1.2,0,0 --script "F160WALK:4.4,FACTORY_STAND:2.6"
#   DISPLAY=:1 ./run.sh                                  手动指定显示器
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY=/home/robot/IsaacLab/.venv/bin/python

if [ -z "${DISPLAY:-}" ]; then
  for d in :1 :0; do
    if DISPLAY="$d" xdpyinfo >/dev/null 2>&1; then export DISPLAY="$d"; break; fi
  done
fi
HEADLESS=0
for a in "$@"; do [ "$a" = "--headless" ] && HEADLESS=1; done
if [ "$HEADLESS" = "0" ]; then
  if [ -z "${DISPLAY:-}" ]; then
    echo "[run] 找不到可用的 X 显示器（:0 / :1）；请在本机桌面终端运行，或 --headless。" >&2
    exit 1
  fi
  xset s off -dpms s noblank 2>/dev/null || true
  echo "[run] DISPLAY=$DISPLAY  已关闭息屏/DPMS"
fi
cd "$ROOT"
echo "[run] 启动 unified_fsm.py $*"
exec "$PY" unified_fsm.py "$@"

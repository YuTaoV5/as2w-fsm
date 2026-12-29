#!/usr/bin/env bash
# AS2-W 合一模型 FSM（F160 原生环境独立版）启动脚本
#   ./run.sh                                             图形界面（自动找显示器）
#   L1/R1 切位置，↑/L2+↑ 切换十档权重，L3 切相机，R2+R3 进入 AnyMotion，Start 返回
#   ./run.sh --headless --script "F160WALK:4.4,FACTORY_STAND:2.6"
#   ./run.sh --headless --lane flat --cmd 1.2,0,0 --script "F160WALK:4.4,FACTORY_STAND:2.6"
#   ./run.sh --model h3d       H3D 2250 平地与楼梯，手柄第 10 档
#   ./run.sh --anymotion-menu   同一窗口显示动作菜单
#   ./run.sh --anymotion 100    同一场景无窗口播放
#   ./run.sh --list-anymotion   动作目录
#   DISPLAY=:1 ./run.sh                                  手动指定显示器
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ -n "${AS2W_PYTHON:-}" ]]; then
  PY=$AS2W_PYTHON
elif [[ -x "$ROOT/../.venv/bin/python" ]]; then
  PY="$ROOT/../.venv/bin/python"
elif [[ -n "${VIRTUAL_ENV:-}" && -x "$VIRTUAL_ENV/bin/python" ]]; then
  PY="$VIRTUAL_ENV/bin/python"
elif [[ -x /home/robot/IsaacLab/.venv/bin/python ]]; then
  PY=/home/robot/IsaacLab/.venv/bin/python
else
  PY=python3
fi

if [ -z "${DISPLAY:-}" ]; then
  for d in :1 :0; do
    if DISPLAY="$d" xdpyinfo >/dev/null 2>&1; then export DISPLAY="$d"; break; fi
  done
fi
HEADLESS=0
for a in "$@"; do case "$a" in --headless|--list-anymotion|--anymotion|--anymotion=*) HEADLESS=1 ;; esac; done
if [ "$HEADLESS" = "0" ]; then
  if [ -z "${DISPLAY:-}" ]; then
    echo "[run] 找不到可用的 X 显示器（:0 / :1）；请在本机桌面终端运行，或 --headless。" >&2
    exit 1
  fi
  echo "[run] DISPLAY=$DISPLAY"
fi
cd "$ROOT"
exec "$PY" unified_fsm.py "$@"

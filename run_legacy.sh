#!/usr/bin/env bash
# AS2-W MuJoCo 键盘 FSM —— 启动脚本
# 用法：
#   ./run_legacy.sh                    图形界面（自动找显示器）
#   ./run_legacy.sh --headless --script "FACTORY_STAND:2,FLATWALK:5"
#   ./run_legacy.sh --anymotion 100,94,103
#   ./run_legacy.sh --legacy-pad       恢复旧手柄映射（D-pad jump/sit/twist/shake + L1/R1 侧空翻/后空翻；R2 AnyMotion 层不变）
#   ./run_legacy.sh                    默认 = 统一手柄层（2026-12-28）：D-pad/L1/R1 基础动作禁用；R2=AnyMotion 层；R3=F160、△=getup、□=v449、PS=stop
#   DISPLAY=:1 ./run_legacy.sh         手动指定显示器
set -e

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY=/home/robot/venvs/mujoco/bin/python
if [ -x /home/robot/venvs/mujoco-l40match/bin/python ]; then
  PY=/home/robot/venvs/mujoco-l40match/bin/python
fi

HEADLESS=0
for a in "$@"; do
  case "$a" in --headless|--list-anymotion|--anymotion|--anymotion=*|--gamepad-test|--gamepad-test=*) HEADLESS=1 ;; esac
done

if [ "$HEADLESS" = "0" ]; then
  if [ -z "${DISPLAY:-}" ]; then
    for d in :1 :0; do
      if DISPLAY="$d" xdpyinfo >/dev/null 2>&1; then
        export DISPLAY="$d"
        break
      fi
    done
  fi
  if [ -z "${DISPLAY:-}" ]; then
    echo "[run] 找不到可用的 X 显示器（:0 / :1）。" >&2
    echo "[run] 请在本机桌面终端运行，或先用 ssh -X 转发，或改用 --headless。" >&2
    exit 1
  fi
  # 2) 关息屏/DPMS：保证演示期间屏幕不黑
  xset s off -dpms s noblank 2>/dev/null || true
  echo "[run] DISPLAY=$DISPLAY  已关闭息屏/DPMS"
fi

cd "$ROOT"
echo "[run] 启动 as2w_fsm.py $*"
exec "$PY" as2w_fsm.py "$@"

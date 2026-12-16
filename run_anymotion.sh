#!/usr/bin/env bash
# AS2-W 官方 AnyMotion 独立脚本（104 动作；长程：播完不回起点、位置累积）
# 用法：
#   ./run_anymotion.sh                         图形界面 + 键盘/手柄（等输入）
#   ./run_anymotion.sh --all --loop            104 全循环长程（窗口）
#   ./run_anymotion.sh --clips 100,2,103 --cycles 3
#   ./run_anymotion.sh --all --headless --out /tmp/any.csv --compare eval/anymotion/official_skills.csv
#   ./run_anymotion.sh --all --cycles 10 --headless     # 长程 1040 clip 批量
#   ./run_anymotion.sh --list
set -e

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY=/home/robot/venvs/mujoco/bin/python

if [ -z "${DISPLAY:-}" ]; then
  for d in :1 :0; do
    if DISPLAY="$d" xdpyinfo >/dev/null 2>&1; then
      export DISPLAY="$d"
      break
    fi
  done
fi

HEADLESS=0
for a in "$@"; do
  [ "$a" = "--headless" ] && HEADLESS=1
done

if [ "$HEADLESS" = "0" ]; then
  if [ -z "${DISPLAY:-}" ]; then
    echo "[run_anymotion] 找不到可用的 X 显示器（:0 / :1）。" >&2
    echo "[run_anymotion] 请在本机桌面终端运行，或先用 ssh -X 转发，或改用 --headless。" >&2
    exit 1
  fi
  xset s off -dpms s noblank 2>/dev/null || true
  echo "[run_anymotion] DISPLAY=$DISPLAY  已关闭息屏/DPMS"
fi

cd "$ROOT"
echo "[run_anymotion] 启动 anymotion.py $*"
exec "$PY" anymotion.py "$@"

#!/usr/bin/env bash
# AS2-W 合一模型 FSM（F160 原生环境独立版）启动脚本
#   ./run.sh                                             图形界面（自动找显示器）
#   （默认手柄 = 统一手柄层 2026-12-28：R2=AnyMotion 保留层/新窗口安全锁定；R3=F160、△=getup、PS=stop、L3=相机、D-pad↑=权重7档；无须额外参数）
#   ./run.sh --headless --script "F160WALK:4.4,FACTORY_STAND:2.6"
#   ./run.sh --headless --lane native4 --cmd 1.2,0,0 --script "F160WALK:4.4,FACTORY_STAND:2.6"
#   ./run.sh --legacy-as2w                              # 老 AS2-W 引擎：v449/F160 合一模型 + AnyMotion 菜单（Y+编号+Enter；R2+方向+L2/R3）
#   ./run.sh --anymotion-menu                           # 老 AS2-W AnyMotion 窗口（同上）
#   ./run.sh --anymotion 100,94,82                      # 老 AS2-W AnyMotion 无窗口序列
#   ./run.sh --list-anymotion                           # 104 个 AnyMotion 编号
#   （AnyMotion/老合一模型必须在老 1.25ms 力矩 plant；新 FSM 正常 F160-native 模式不受影响；其余参数转发给老 as2w_fsm）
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
for a in "$@"; do case "$a" in --headless|--list-anymotion|--anymotion|--anymotion=*) HEADLESS=1 ;; esac; done
if [ "$HEADLESS" = "0" ]; then
  if [ -z "${DISPLAY:-}" ]; then
    echo "[run] 找不到可用的 X 显示器（:0 / :1）；请在本机桌面终端运行，或 --headless。" >&2
    exit 1
  fi
  xset s off -dpms s noblank 2>/dev/null || true
  echo "[run] DISPLAY=$DISPLAY  已关闭息屏/DPMS"
fi
cd "$ROOT"
# AnyMotion 内建入口（2026-12-28）：默认 GUI 里按 F 或手柄 R2+R3 → 新 FSM 退出码 42 →
# 老 AS2-W AnyMotion 窗口（官方 1.25ms 力矩 plant；Y+1..104+Enter / R2 选动作+L2/R3 播放）；
# 关闭 AnyMotion 窗口后自动回到新 FSM。--legacy-as2w / --anymotion-menu / --anymotion / --list-anymotion
# 仍走原有直通老 FSM 的路径（不进入此循环）。AS2W_LEGACY_DIR 可指定老 as2w_fsm 目录。
OLD="${AS2W_LEGACY_DIR:-}"
if [ -z "$OLD" ]; then
  for d in "$ROOT/.." "/home/robot/as2w_fsm" "$ROOT/../as2w_fsm"; do
    if [ -f "$d/as2w_fsm.py" ]; then OLD="$(cd "$d" && pwd)"; break; fi
  done
fi
export AS2W_ANYMOTION_MARKER="$ROOT/logs/.anymotion_switch.$$"
while true; do
  rm -f "$AS2W_ANYMOTION_MARKER"
  echo "[run] 启动 unified_fsm.py $*"
  set +e
  "$PY" unified_fsm.py "$@"
  RC=$?
  set -e
  if [ -f "$AS2W_ANYMOTION_MARKER" ] || [ "$RC" = "42" ]; then
    rm -f "$AS2W_ANYMOTION_MARKER"
    if [ -n "$OLD" ] && [ -f "$OLD/as2w_fsm.py" ]; then
      echo "[run] → AnyMotion：老 AS2-W 窗口（Y+1..104+Enter；手柄 R2+←/→ 选动作、↑/↓ 家族、R2+L2 或 R2+R3 播放、R2+L3 预览；关闭窗口后自动回新 FSM）"
      set +e
      bash "$OLD/run.sh" --unified-pad   # old FSM viewer default includes AnyMotion; --anymotion-menu is a new-FSM-only flag
      ARC=$?
      set -e
      echo "[run] ← AnyMotion 窗口关闭（rc=$ARC），回到新 FSM..."
      continue
    fi
    echo "[run] 找不到老 AS2-W 目录（设 AS2W_LEGACY_DIR=/path/to/as2w_fsm）" >&2
    exit 42
  fi
  exit "$RC"
done

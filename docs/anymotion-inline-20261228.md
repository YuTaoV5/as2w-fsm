# 新 FSM 默认 `./run.sh` 直接带 AnyMotion（F / R2+R3 切换；像 as2w_fsm 一样有文字提示）— 2026-12-28

## 需求

用户：新 FSM 直接运行 `run.sh` 就能带 AnyMotion，界面能像 `as2w_fsm` 有文字提示。

## 为什么不是把 AnyMotion 塞进 F160-native 窗口

AnyMotion release v010 + live 适配（`anymotion_fsm.LiveMotion`）只验证/断言 **老 AS2-W 1.25 ms Euler+pyramidal 力矩 plant**；新 FSM 正常窗口是 **F160-native**（27.5 kg、5 ms implicitfast/elliptic、位置执行器）——硬套会改变物理、结果不可信。因此保留正常 F160-native 模式，同时在 **默认 `./run.sh` 内建一个无缝切换**：

```
新 FSM 窗口（默认 ./run.sh，F160-native：D04/D05/PP5/W3/… + 统一手柄层）
    │  按 键盘 F  或  手柄 R2+R3
    ▼
老 AS2-W AnyMotion 窗口（官方 1.25 ms 力矩 plant；v449/F160 合一 + AnyMotion 菜单；as2w_fsm 原版文字提示）
    │  关闭 AnyMotion 窗口（点 X / 正常退出）
    ▼
自动回到新 FSM 窗口（run.sh 循环重新启动）
```

- 一次只运行一个窗口/一个手柄读取进程 → 不抢手柄、不误触；新 FSM 正常窗口里 **R2 仍是安全锁定**（松杆、忽略 D-pad/按键、不改 lane/权重/模型）；**R2+R3 = 切 AnyMotion**（新窗口语义；老窗口里 R2+R3 仍是 AnyMotion 播放）。
- **不是默认直接播动作**：AnyMotion 是 104 个固定高动态技能；默认先进入新 FSM，按 F/R2+R3 打开 AnyMotion 菜单（和 `as2w_fsm` 一样用 Y+编号+Enter 或手柄选动作）。

## 操作（默认 `./run.sh`，无需额外参数）

1. `cd /home/robot/unified_fsm && ./run.sh`（默认；自动找 `/home/robot/as2w_fsm`；本地仓库自动找 `unified_fsm/..`；`AS2W_LEGACY_DIR` 可指定）。
2. 新 FSM 窗口：
   - 顶部中央新增 HUD 文字：**`ANYMOTION  F / R2+R3  →  老 AS2-W 窗口  (Y+1..104+Enter  R2+←/→ 选动作  R2+↑/↓ 家族  R2+L2/R3 播  R2+L3 预览)`**
   - 终端启动时打印 `[anymotion] 内建入口：键盘 F 或手柄 R2+R3 → 老 AS2-W AnyMotion 窗口；...`
   - **键盘 `F`** 或 **手柄 `R2 + R3`** → 新 FSM 关窗（退出码 42 + sentinel 文件 `logs/.anymotion_switch.PID`，即使 GL 关闭时崩溃也能识别）→ `run.sh` 自动启动老 AS2-W AnyMotion 窗口。
3. 老 AnyMotion 窗口（`as2w_fsm` 原版，完整文字提示）：
   - 终端：`[AnyMotion] Y + 1..104 + Enter | R2 + □100 △82 ○70 L1 103 R1 94 | Select=PASSIVE`、`[AnyMotion] Hold R2: ←/→ browse ↑/↓ family L3 preview L2 or R3 play`、`[AnyMotion] armed [...]`、`[AnyMotion] <clip> -> FACTORY_STAND pass=True ...`；手柄选择时画面显示 `#100 Q2Q_jump [family] ... R2 + L2 play` 等。
   - 键盘：`Y` + 编号 + `Enter`；手柄：先按住 **R2**，D-pad ←/→ 选动作、↑/↓ 换家族，保持 R2 再扣 **L2** 确认或按 **R3** 确认；`R2+L3` 预览；`R2+□100 △82 ○70 L1 103 R1 94` 直选；`R2+R3` 播当前；`Select=PASSIVE`；R2 松开脱离 AnyMotion 层。
   - 老窗口基础层：`2`=v449、`v`/`R3`=F160、`△`=getup、`○`=stand、`×/PS`=stop、`L1/R1`/D-pad 基础动作在 `--unified-pad` 下禁用（R2 层不变）。
4. **关闭 AnyMotion 窗口**（点窗口 X / Ctrl+C 等正常退出）→ `run.sh` 打印 `[run] ← AnyMotion 窗口关闭（rc=…），回到新 FSM...` → 自动重新打开新 FSM（默认状态/READY；新 FSM 的 AnyMotion 前状态不保留，因为换 plant/进程）。
5. 也可继续用原有直达方式：`./run.sh --anymotion-menu`（直接老 AnyMotion 窗口）、`./run.sh --legacy-as2w`（老 v449/F160+AnyMotion）、`./run.sh --anymotion 100,94,82`、`./run.sh --list-anymotion`。

- `F` 是 **新 FSM 窗口/终端** 的键；进入老 AnyMotion 窗口后 `F` 仍是老 FSM 的 sideflip，别在老窗口按 F 期望切换。老窗口里没有回新 FSM 的键——关闭窗口即自动回。
- 新 FSM 正常窗口的 R2+R3 是可重复的切换入口；R2 单按/R2+其他仍是安全锁定（不会改 lane/权重/模型/不触发动作）。
- HUD 5 个文字框：MODEL（左上大）、STATE（右上）、SWITCH/重接（左下）、cmd/pose（右下）、**ANYMOTION（顶部中央）**。

## 实现

- `unified_fsm/run.sh`：`unified_fsm.py` 外层 `while` 循环；环境变量 `AS2W_ANYMOTION_MARKER="$ROOT/logs/.anymotion_switch.$$"`；子进程退出后若 marker 存在或 `rc==42` → `bash "$OLD/run.sh" --unified-pad`（老 FSM viewer 默认含 AnyMotion；**不能传 `--anymotion-menu`**，那是新 FSM 自己的 flag）→ 老窗口关闭后 `continue` 重开新 FSM；普通退出/`--headless`/`--legacy-as2w` 等仍按原返回值退出（legacy 直通模式由新 FSM `os.execv` 老 run.sh，不进入循环）。
- `unified_fsm.py`：`key_cb` 与 `stdin_loop` 截获 `f/F`（打印 `[anymotion] F → ...`，设 `anymotion_switch`）；GUI loop 处理手柄 `anymotion` action；退出时写 sentinel + `sys.exit(42)`；`build_hud_texts` 增加第 5 个 `GP.mjGRID_TOP` 文字 `ANYMOTION F / R2+R3 → ...`；启动横幅 `[anymotion] 内建入口...`、`[pad]` 更新。
- `unified_fsm/gamepad.py`：R2 层中 `R2+R3` 在 R2 按下期间发 `anymotion` action（一次）；其他 R2+方向/按键仍全部抑制；R2 单按安全锁定不变。
- 老 FSM 未改（本次）；已有 `--unified-pad` 默认 ON、`[pad]`/`[AnyMotion]` 文字提示与 `MotionPicker` 画面标签。

## 复验（P3；SIM_ONLY）

- 综合测试 **103 OK / 2 FAIL**（2 FAIL 仍为原有 F160 lab+10°/flightB 楼梯；新增 `test_anymotion_inline_entry` 通过；`test_gamepad` 增 R2+R3→anymotion、R2+△/□/D-pad 仍抑制；`test_hud_overlay` 增顶部中央 ANYMOTION 文字、5 个文字框；`run.sh` 静态含 marker/rc42/`run.sh --unified-pad` 且不再传 `--anymotion-menu`）。`eval/anymotion_inline_20261228/test_unified_fsm_103_ok_2_fail.log`。
- Xvfb 默认 `./run.sh --no-gamepad`：日志含 `[anymotion] 内建入口...`；无 `overlay error`（5 文字框正常）；`eval/anymotion_inline_20261228/xvfb_default_runsh.log`。
- **Xvfb + pty 实际按 F**（延迟 9 s 发送 `f`，`eval/anymotion_inline_20261228/xvfb_F_switch_anymotion.log`）：
  - 新 FSM：`[anymotion] F → 老 AS2-W AnyMotion 窗口...` → `[anymotion] 关闭新 FSM 窗口 → ...`
  - `run.sh`：`[run] → AnyMotion：老 AS2-W 窗口...` → `[run] 启动 as2w_fsm.py --unified-pad`
  - 老 FSM：`[pad] --unified-pad: ...`、`[pad] Sony ... DualSense`、`[AnyMotion] Y + 1..104 + Enter | R2 + □100 ...`、`[AnyMotion] Hold R2: ←/→ browse ↑/↓ family L3 preview L2 or R3 play`、`[keys] scene flat/as2w_scene.xml state FACTORY_STAND` → **AnyMotion 文字提示已出现**。
  - 测试由 timeout 结束（Xvfb 无人工点 X）；run.sh 的“关闭 AnyMotion 窗口→自动回新 FSM”循环逻辑在 rc=2/旧窗口退出时已验证会 `[run] ← AnyMotion 窗口关闭...` → `[run] 启动 unified_fsm.py ...` 回到新 FSM。真实桌面点 X 关窗走同一退出路径。
- 未在本轮做：真实显示器上手动点 X 的完整回合（受 Xvfb 限制）；104 动作逐一重放（原老 FSM 已验，本次未重跑）；R2+R3 硬件实按（已用 synthetic packet 测试 R2+R3→`anymotion`；键盘 F 走真实 pty）。

## P3 状态

- 新代码已上传 `/home/robot/unified_fsm`（`unified_fsm.py` 19:38:02、`run.sh` 19:39:46、`gamepad.py` 19:35:26、tests）。
- **当前 GUI PID 594469（19:21:10 启动）早于本次上传，仍不含 inline AnyMotion 切换**（用户 19:41 仍活跃测试 D05，未打断）；关窗后重新 `./run.sh --lane lab`（或默认 `./run.sh`）即用新默认：按 **F / R2+R3** → AnyMotion 老窗口 → 关闭自动回新 FSM。

## 边界

- AnyMotion/老 FSM 仍 **SIM_ONLY、未真机放行**；老窗口的 S8 起身/v449/F160 与老 plant 原样；新 FSM 正常模式（V12、D04/D05/PP5、统一手柄）不变。
- 切到 AnyMotion 会**丢弃新 FSM 当前状态**（换 plant/进程，AnyMotion 完回新 FSM 是 READY 默认）；若需要保持状态，使用 `--anymotion 100,94,82` 单独回放或 `--anymotion-menu` 单独窗口。
- AnyMotion 104 动作为固定高动态技能段，不是连续行走；失败/保护按老 FSM 逻辑；**不构成真机许可**。

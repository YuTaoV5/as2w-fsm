# 默认 `./run.sh` 内建 AnyMotion（F / R2+R3；像 as2w_fsm 的文字提示）— 2026-12-28

- 方案/操作表：`../../../docs/anymotion-inline-20261228.md`。
- 默认 `./run.sh`（新 FSM）：
  - 顶部中央 HUD：`ANYMOTION F / R2+R3 → 老 AS2-W 窗口 (Y+1..104+Enter R2+←/→ 选动作 R2+↑/↓ 家族 R2+L2/R3 播 R2+L3 预览)`；终端 `[anymotion] 内建入口...`。
  - **键盘 F / 手柄 R2+R3** → 新 FSM 写 sentinel+exit42 → `run.sh` 启老 AS2-W AnyMotion 窗口（`--unified-pad`，含 `[AnyMotion] Y + 1..104 + Enter ...`、`Hold R2: ←/→ browse ↑/↓ family L3 preview L2 or R3 play`、MotionPicker 画面 `#... [family]` 标签）→ 关闭后自动回新 FSM。
  - R2 单按/R2+其他在新窗口仍安全锁定；老窗口 R2 层为 AnyMotion（R2+←/→、↑/↓、L2/R3、L3、□100 △82 ○70 L1 103 R1 94）。
  - 直达仍可：`--anymotion-menu` / `--legacy-as2w` / `--anymotion 100,94,82` / `--list-anymotion`。
- 测试：`test_unified_fsm_103_ok_2_fail.log`（**103 OK / 2 FAIL**；2 为已知 F160 lab+10°/flightB 楼梯；新增 `test_anymotion_inline_entry`；`test_gamepad` R2+R3→anymotion 且 R2+其他仍抑制；HUD 5 文字框 + ANYMOTION；run.sh 静态 marker/rc42/`--unified-pad`）。
- Xvfb：`xvfb_default_runsh.log`（默认 `./run.sh --no-gamepad` 出现 `[anymotion] 内建入口...`；无 overlay error）；`xvfb_F_switch_anymotion.log`（pty 延迟 9s 发 F：新 FSM `[anymotion] F →` → exit → `run.sh → AnyMotion` → 老 FSM `[AnyMotion] Y + 1..104 + Enter`、`Hold R2...`、`[pad] --unified-pad`、`flat/as2w_scene.xml`；随后旧窗口被 timeout 结束；rc=2 时 wrapper 已验证会回新 FSM）。真实桌面手动点 X 的完整回合未人工做（Xvfb 限制）。
- P3：code 已上传（unified_fsm 19:38:02、run.sh 19:39:46、gamepad 19:35:26）；**当前 GUI PID 594469（19:21:10 启动）仍不含 inline AnyMotion 切换**（19:41 活跃测试 D05，未打断）；关窗重启 `./run.sh` 后按 **F / R2+R3**。
- 边界：AnyMotion/老 FSM SIM_ONLY 未真机放行；切换丢弃新 FSM 当前状态（回新 FSM 为 READY 默认）；不改变新 FSM 正常权重/统一手柄/AnyMotion 老 plant 合同。

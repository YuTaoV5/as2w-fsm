# 统一手柄层 / R2 无冲突配置（2026-12-28，SIM_ONLY）

- 方案与完整按键表：`../../../docs/gamepad-unified-20261228.md`。
- 新 FSM：`gamepad.py` SYN 整包解码 + **R2=AnyMotion 保留层/新窗口安全锁定**（松杆、忽略所有方向/按键、L2 不 fine）；`△=getup(V12)`、`R3=F160`、`L3=camera`、`PS=stop`；D-pad↑ 7 档权重、←→ lane、↓ spawn 不变。
- legacy：wrapper 自动给老 FSM 加 `--unified-pad` → 基础 D-pad/L1/R1 禁用（不会误触旧空翻/jump），**R2 层保留**（R2+←/→ browse、R2+↑/↓ family、R2+L2/R3 play、R2+L3 preview、R2+□100 △82 ○70 L1 103 R1 94）；R3=F160、△=getup、□=v449、PS=stop。旧 FSM 单独启动默认不变。
- 测试：`test_unified_fsm_98_ok_2_fail.log`（98 OK / 2 FAIL；2 为已知 F160 lab+10°/flightB 楼梯；test_gamepad 增 R2 safe-lock 报告，mapping/static/pad actions 更新：△getup READY→FS、R3 F160、L3 camera、PS stop）。
- 旧 FSM：`old_test_gamepad_unit.log`（`ALL GAMEPAD LOGIC TESTS PASSED` + `UNIFIED PAD GUEST LOGIC PASSED`）。
- legacy wrapper：`legacy_unified_pad_headless.log`（`--legacy-as2w --headless` 自动 `--unified-pad`，v449→FS rc0）；`legacy_unified_pad_xvfb.log`（Xvfb 启动老窗口 OK）。
- P3：用户 GUI PID 519139（16:50:39）仍在旧映射下测试（CSV 17:08 增长）；新代码已上传，**重启窗口后生效**；未打断。旧 FSM `/home/robot/as2w_fsm/as2w_fsm.py` 已更新。
- 边界：SIM_ONLY；AnyMotion/老 S8/v449/F160 未真机放行；D04 HOLD；新 FSM 正常窗口不播 AnyMotion（R2 仅安全锁定）。

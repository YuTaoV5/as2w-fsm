# 统一手柄层 / R2 无冲突配置（2026-12-28，SIM_ONLY）

- 方案与完整按键表：`../../../docs/gamepad-unified-20261228.md`。
- 新 FSM：`gamepad.py` SYN 整包解码 + **R2=AnyMotion 保留层/新窗口安全锁定**（松杆、忽略所有方向/按键、L2 不 fine）；`△=getup(V12)`、`R3=F160`、`L3=camera`、`PS=stop`；D-pad↑ 7 档权重、←→ lane、↓ spawn 不变。
- legacy：wrapper 自动给老 FSM 加 `--unified-pad` → 基础 D-pad/L1/R1 禁用（不会误触旧空翻/jump），**R2 层保留**（R2+←/→ browse、R2+↑/↓ family、R2+L2/R3 play、R2+L3 preview、R2+□100 △82 ○70 L1 103 R1 94）；R3=F160、△=getup、□=v449、PS=stop。旧 FSM 单独启动默认不变。
- 测试：`test_unified_fsm_98_ok_2_fail.log`（98 OK / 2 FAIL；2 为已知 F160 lab+10°/flightB 楼梯；test_gamepad 增 R2 safe-lock 报告，mapping/static/pad actions 更新：△getup READY→FS、R3 F160、L3 camera、PS stop）。
- 旧 FSM：`old_test_gamepad_unit.log`（`ALL GAMEPAD LOGIC TESTS PASSED` + `UNIFIED PAD GUEST LOGIC PASSED`）。
- legacy wrapper：`legacy_unified_pad_headless.log`（`--legacy-as2w --headless` 自动 `--unified-pad`，v449→FS rc0）；`legacy_unified_pad_xvfb.log`（Xvfb 启动老窗口 OK）。
- **默认 run.sh（2026-12-28 追加）**：老 FSM `./run.sh` 默认统一手柄层（`--unified-pad` 默认 ON；`--legacy-pad` 回退旧空翻/D-pad）；新 FSM `./run.sh` 默认即统一层；`old_viewer_default.log`（默认打印 `[pad] --unified-pad ...`）/`old_viewer_legacy.log`（`--legacy-pad` 旧映射）/`old_runsh_default_pad.log`/`old_runsh_legacy_pad.log`/`old_runsh_default_headless.log`。
- P3：当前 GUI **PID 540523（17:27:33 启动）** 已加载统一手柄层（`gamepad.py` mtime 17:09:16 < 启动；CSV `gui_20261228_172735.csv` 活跃）；前一 PID 519139 已退出。旧 FSM `/home/robot/as2w_fsm/as2w_fsm.py` 已更新（默认 unified-pad；`--legacy-pad` 可回退）。
- 边界：SIM_ONLY；AnyMotion/老 S8/v449/F160 未真机放行；D04 HOLD；新 FSM 正常窗口不播 AnyMotion（R2 仅安全锁定）。

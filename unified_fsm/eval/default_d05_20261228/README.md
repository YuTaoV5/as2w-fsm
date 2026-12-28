# 新 FSM 默认权重 = HIM-P9500-D05 student_048（D05-048） — 2026-12-28

- 详述：`../../../docs/default-d05-20261228.md`。
- `DEFAULT_MODEL = "him_p9500_d05"`；默认 `./run.sh` / `--model` 缺省 / `UnifiedFSM()` 默认 / HUD `[default]` = D05-048（HIM342；HOLD/SIM_ONLY）；`j` / `--model w3l_2000` 保留旧默认；默认 lane 仍 spawn；九档环顺序不变（当前 D05 时 D-pad↑ 下一档 = PP5）。
- 测试：`test_unified_fsm_103_ok_2_fail.log`（**103 OK / 2 FAIL**；2 为已知 F160 lab+10°/flightB 楼梯）；`default model = HIM-P9500-D05 student_048 (D05-048): DEFAULT_MODEL / fresh UnifiedFSM / CLI without --model (FLATWALK full W 3 s → FS, model him_p9500_d05, x>2.1) OK   DEFAULT_MODEL=him_p9500_d05 f0.model=him_p9500_d05 cli_model=him_p9500_d05 rc=0 end=(+7.63,-7.77) FACTORY_STAND`；HUD `**D05-048 default**` OK（D05 标签 `[default/SIM_ONLY/HOLD]`，w3l_2000 不再 default）；`AnyMotion single-window entry ... OK run.sh=True py=True single=True gamepad=True hud=True`。
- P3：已上传 `unified_fsm.py`/tests；当前 GUI PID 623222（20:21:44 启动）早于单窗口（20:25:57）与默认 D05 改动 → **必须关窗重启 `./run.sh`**；重启后左上 `MODEL HIM-P9500-D05 student_048 [default/SIM_ONLY/HOLD]`、`[default] --model 默认 = HIM-P9500-D05 ...`、`[keys] W/默认=D05-048`。
- 边界：D05-048=round48 中间点（r01 64 轮最终 student_064 未纳入）；HOLD/SIM_ONLY，不可真机；默认改动不改权重/合同/评估结论；默认 lane spawn 未改；104 动作/真实显示器人工交互本轮未重复。

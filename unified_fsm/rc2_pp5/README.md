# rc2_pp5 — HIM-D04-032-PP5 控制器原样副本

来源：`03-仿真sim2sim/仿真证据/HIM-032-稳定优先过渡-20261228/HIM-D04-032-PP5-SIM_ONLY-20261228.zip`（SHA **`f743b754…`**；1,623,913 B）；原包完整副本 `../eval/pp5/HIM-D04-032-PP5-SIM_ONLY-20261228.zip`。

- `pp5.py`：**原样复制**（SHA `19d95955c7dcf2e5de24cdc8b5d4ebaa8ed2b0f73085a38f94f783252d29817c`；`Transition`/`fk`/`targets`；`mode='pp5'`，`dwell=16`、`coast=.90`、`yaw_scale=.78`、姿态恢复/零杆逻辑）。
- 目录内还有 `pp5_manifest.json`、`PP5.sha256`、`pp5_summary.json`、`pp5_extended.json`、`pp5_risks.csv`、`pp5_per_case.csv`、`audit_pp5.py`、`report_pp5.py`、`README.md`（原包评估报告）。
- FSM 适配见 `../pp5_pilot.py`：`PP5Pilot(sim, high=d04, stable=p9500, slow=d03)`；`Transition` 不改；三个 W2Pilot 的 `.sess/.inp` 共用 `high.obs` 的 342 维共享历史；动作 = `targets(a, sim.default, flags)`；`apply_targets` + `sim.step(4)`；每次进入/重置调用 `pp5.reset()`（`t.reset()` 清 shared history + `low/slow` reset）。
- 模型来源：`high` = `../models/him_p9500_d04/policy.onnx`（0a7eb835…，student_032）；`stable` = `../models/him_p9500_dag2/policy.onnx`（a3d905fe…，D01 dag2）；`slow` = `../models/him_p9500_d03/ppo_0100.onnx`（019d7961…，D03 ppo_0100）。
- 原包验证脚本 `verify_pp5.py` 断言其 `unified_fsm.py` 为旧 SHA `b4648008…`；当前新 FSM 已加入 D04/PP5/手柄等改动，不能用原断言直接跑；`pp5.py`/world/model SHAs 均已核对一致，FSM 侧用 `test_pp5_controller` + 烟测验证（见 `../eval/pp5/README.md`）。

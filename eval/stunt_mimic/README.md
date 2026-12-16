> **状态：Stunt42 技能库已全部移除（2026-12-16）。** 这些记录仅作为历史复现证据保留：此前只按"末态稳定 / 交付包 functional"筛出 6 个，但中间动作（翻转/跟踪）不达标；FSM 已删除 `STUNTRUN`、`policies/stunt_runs/`、`assets/stunt_runs/` 以及全部键盘/手柄 Stunt42 组合键。

# eval/stunt_mimic/ — Stunt42（交付包 42 个已有权重）复现证据（2026-12-16，P3）

- `stunt42_repro_summary.csv` / `.json`：42 个 run 的复现汇总（与交付包 `eval.json` 逐项一致；`status=OK` 42/42；`pass=1`、`pass_functional=6`、`pass_track=1`、`pass_v2=1`、`stance_pass=7`、`limits_pass=19`）。
- `stunt42_verify.log`：交付包 `verify/verify.py` 13/13 检查通过（ONNX/actor parity 最坏 1.92e-6）。
- `stunt42_repro.log`：逐 run 重跑日志（`sim/eval_closedloop.py`，mujoco 3.2.3 + onnxruntime 1.23.2，按原参考/原 seed/原 reset-mode）。
- 完整复现记录见 `eval/anymotion/repro-20261216-README.md` 的 B 节。
- **技能库只保留 `functional` 通过的 6 个**（`#12 H2Q_jump_s0`、`#29 Q2Q_back360_s436_warm_opt`、`#32 Q2Q_jump_s0`、`#33 Q2Q_jump_s0_100iter_redo`、`#39 Q2Q_left360_s450_dr`、`#41 control_backflip_s436`），在 `policies/stunt_runs/` 重新编号 1–6；其余 36 个已移除（本文件保留完整 42 个复现记录作为依据）。
- 注意：门控是在交付包标定环境（地面 µ=1.0）下；本 FSM 世界地图 µ=0.62，落点可能略有出入（6 个在本机 FSM 复跑均末态站定）。

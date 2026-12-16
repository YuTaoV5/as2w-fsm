# policies/stunt_runs/ — Stunt42（42 个 run 的权重）

来自 `as2w-stunt-mimic-20261210` 交付包 `as2w-stunt-mimic-sim-pkg-20261210/weights/runs/*/policy.onnx`（42 个 run，覆盖 29 个 motion 标签；SHA-256 与交付包一致）。
`index.json` 记录：编号（1–42）、run 名、motion、family、参考帧数、seed、reset_mode（`ref` / `settle`）、onnx/ref 相对路径，以及交付包判定标记（`eval_pass` / `eval_pass_functional` / `eval_pass_track` / `eval_pass_v2` / `eval_stance_pass` / `eval_limits_pass`；与 2026-12-16 P3 复现汇总一致）。

FSM 合同（与 `StuntMimic` 旧 11 个 STUNT 技能相同）：
- obs 57 = ang_vel_b×0.25 | projected_gravity_b | phase triple | 12 腿 q−nominal + 4 零轮 | dq×0.05 (16) | last_action (16)
- act 16 = 12 腿残差（scale 0.125/0.25/0.25，clamp ±0.19）+ 4 轮残差（scale 5.0，clamp ±6.0）；target = ref[phase] + 残差，腿 clamp 关节限位±0.008、轮 ±65
- 参考跑完后 hold 最后目标 1.0 s（对齐 `eval_closedloop --hold 1.0`），再按 `upright<0.80` 决定 `GETUP` 或 `FACTORY_STAND`（仅 `STUNTRUN`）。

通过标记（交付包合同、µ=1.0；本 FSM 地图 µ=0.62，落点可能略有出入）：
- `pass` / `pass_track`：1/42 —— `#33 Q2Q_jump_s0_100iter_redo`
- `pass_functional`：6/42 —— `#12 H2Q_jump_s0`、`#29 Q2Q_back360_s436_warm_opt`、`#32 Q2Q_jump_s0`、`#33`、`#39 Q2Q_left360_s450_dr`、`#41 control_backflip_s436`
- `stance_pass` 7/42、`limits_pass` 19/42（完整见 `index.json` / `--list-skills`）
其余 36 个为交付包判定未过，仍全部编入（`x+编号+回车`）供复现与观察失败模式；失败会摔倒并自动 `GETUP`。

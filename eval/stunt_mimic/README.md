# eval/stunt_mimic/ — Stunt42（42 个已有权重）复现证据（2026-12-16，P3）

- stunt42_repro_summary.csv / .json：42 个 run 的复现汇总（与交付包 eval.json 逐项一致；status=OK 42/42；含 pass、pass_functional、pass_track、pass_v2、stance_pass、limits_pass 与 max_core_diff）。
- stunt42_verify.log：交付包 erify/verify.py 13/13 检查通过（ONNX/actor parity 最坏 1.92e-6）。
- stunt42_repro.log：逐 run 重跑日志（sim/eval_closedloop.py，mujoco 3.2.3 + onnxruntime 1.23.2，按原参考/原 seed/原 reset-mode）。
- 完整复现记录见 eval/anymotion/repro-20261216-README.md 的 B 节；FSM 内的 42 个权重/编号见 policies/stunt_runs/README.md。
- 注意：eval.json 的通过/失败门控是在交付包标定环境（地面 µ=1.0）下；本 FSM 世界地图 µ=0.62，落点可能略有出入（见根 README 的 Stunt42 说明）。

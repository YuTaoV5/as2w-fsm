# P3 楼梯专家 · 主推 primary（U11a m40）—— 存档，未接入 FSM

- 来源：`/home/robot/as2w-handoff-20261209/deploy-package-p3-20261217/model/primary/`（2026-12-17 候选版；**未上真机/未 ARM64 构建**）。
- `policy.onnx` SHA256 = `bcf51c128bc07c39fa6a240225cb16dec73c022b8c4315ef16938481abdcd755`（与 `deploy.yaml`/`export.json` 一致）。
- 能力：**上行楼梯专家**（慢速 0.30–0.38 m/s，建议 0.32；直行航向保持；`yaw_ref`=台阶轴）；不能走平地/转向/停启/下行。训练包络：riser 0.10–0.20 m、tread 0.30–0.90 m、宽 1.6–4.0 m、n 2–9。
- 合同：486 obs（6×81 = gyro*0.25 | gravity | (vx,e_yaw,wz)*(2,2,0.25) | q-STAND(轮 q=0) | dq*0.05 | last_action(Option A 后) | proprio 24）；16 act；**ONNX 输出=最终动作**（腿 EMA 0.6、轮 cap ±0.5813953、clip ±100 已烘入图）；只做 Option A 相位软限位 → 腿 `STAND+0.25a`（kp55/kd2，effort 60/60/90/15）、轮 `10a` rad/s（kp0/kd2）；开始 settle 30 步（vx=0，航向保持），然后 vx=0.32。
- **当前 FSM 未接入**（用户 2026-12-18"楼梯专家先不替换"）；本目录仅存档。参考实现：`tools/p3_stair_policy.py`、`tools/p3_stair_ref_policy.py`；探针：`tests/probe_new_stairs.py`。详见 `docs/p3-stair-handoff-20261217/00-ARCHIVE-NOTE.md` 与 `README.md`（候选版能力/未达项）。
- 未达项（如实）：空抬/早抬 43/48%、clean 22%、左后轮 clear 0.9 cm、full_clear 49%、覆盖 85%（51/60）、fold 168.9°；下行/统一未成；真机未验证。

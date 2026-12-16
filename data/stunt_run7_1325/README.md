# run7 / iter1325 — 侧空翻候选 checkpoint（2026-12-10）

> **状态：nominal 最佳候选（MuJoCo only，真机 0，未做部署合同）。**
> 运行时 55/2，不改增益；参考 `refs_opt/Q2Q_left360.npz`（103 帧）+ 策略。

## 身份

| 项 | 值 |
|---|---|
| 来源 | `dr_sideflip/run7`（从 run5/iter1050 续训，加强 DR + hold128 + `HOLD_FREEZE=103`） |
| ckpt | `model_1325.pt` |
| ONNX | `policy.onnx`，785 078 B，SHA256 `88f2e4d0e2c92fa1a3c5c603721442842cd7483011b98481fff5f0dd56e45b0c` |
| actor npz | `actor_weights.npz`，SHA256 `728d15f9ce50318535aaa1d231c1c25bd6cd94abc56a6fc1200a8858160331b1` |
| 备用 actor | `run7_1325.npz`（同一权重，numpy 直读），SHA256 `b5fc2b23adaec8a1feae5e288a58985ccad454330dade6312fb86cbd650650d8` |

## 指标（50-seed，jitter 0.008）

- FACTORY_STAND **50/50**（无 PASSIVE/GETUP）
- q_excess **0.0000~0.0017**
- winding **357.8~358.2°**
- final up **1.000**、z 0.448~0.450
- peak speed 0.956~0.973

包内 eval（seed0）：q 0.0094、quat_err 0.068、tail true、z 0.432；
`pass_functional_tail=false` 仅因相对 `z_err=0.084 >0.08`（用户绝对 z 0.42~0.50 通过）。

## 文件

- `eval/run7_1325_panel50.csv`：逐 seed 面板
- `eval/eval.json`：包内 nominal（seed0）
- `eval/dr_panel.json`：8 条件 × 3 seed
- `checkpoint/`：ONNX + actor + export.json

详见 [`../侧空翻优化结果-run7-1325-20261210.md`](../侧空翻优化结果-run7-1325-20261210.md)。
**不构成运动许可。**

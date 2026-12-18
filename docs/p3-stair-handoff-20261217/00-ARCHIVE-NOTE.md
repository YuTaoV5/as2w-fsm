# P3 楼梯专家交付包 —— 存档说明（未接入 FSM）

> **状态（2026-12-18）**：按用户决定"**楼梯专家先不替换**"，本包只作为**存档/后续替换材料**保留；**当前 `as2w_fsm.py` 没有接入 P3 楼梯专家**，FSM 仍是原本体配置（v449 走平路与自动爬 lab/flightB/C/石阶）。
> 来源：P3 机 `/home/robot/as2w-handoff-20261209/deploy-package-p3-20261217/`（2026-12-17 交付，候选版，未上真机）。
> 本目录 = 交付包 `README.md`、`MANIFEST.json`、`SHA256SUMS.txt`、关键 docs（选型/评估/接口/观测/测试卡/门控/回滚）的原样副本。

## 仓库内保留的资产

| 路径 | 内容 |
|---|---|
| `policies/p3_stair_u11a_m40/` | **主推 primary** `policy.onnx`（SHA `bcf51c12…`，486 obs / 16 act）+ `deploy.yaml` + `export.json` + README |
| `policies/p3_stair_u10a_m120/` | 备选 fallback `policy.onnx`（SHA `5a73c41d…`，486 obs）+ `deploy.yaml` + `export.json` + README |
| `tools/p3_stair_ref_policy.py` | 交付包 `deploy_patch/ref_p3_policy.py` 原样副本（numpy 黄金参考：obs 486 / Option A / proprio / DDS 映射） |
| `tools/p3_stair_policy.py` | FSM 侧独立策略模块（ONNX 推理 + obs 486 + Option A + PD 目标；与黄金参考逐项对齐，**当前未被任何入口 import**） |
| `tests/probe_new_stairs.py` | 新楼梯（宽踏面/长楼梯）几何校验 + 用上述模块做的 P3 专家独立探针（不经过 FSM） |
| `eval/world_wide_long_stairs_20261218/` | 新楼梯 + P3 探针 + FSM 回归日志 |

## 能力边界（交付包原文，引用时必须如实）

- **上行楼梯专家**（慢速 0.30–0.38 m/s，建议 0.32；直行航向保持；`yaw_ref` = 台阶轴；`wz=0`）；**下行 0、长距离直行 S7 0–2/16、停启 S8 0/12、转向 S6 0/16** → 不能替代 v449 的平地/转向/下行。
- 训练包络：riser 0.10–0.20 m、tread 0.30–0.90 m、宽 1.6–4.0 m、n 2–9、μ 0.5–1.1；宽 1.2 m 实验室楼梯 / 30 cm 石阶在包络外（实测会掉）。
- 主推 U11a m40 未达目标项：空抬/早抬 43/48%、clean 22%、左后轮 clear 0.9 cm、full_clear 49%、覆盖 85%、fold 168.9° 等；真机/ARM64 构建未做。详见 `README.md`、`DEPLOY_EVAL_REPORT.md`。

## 2026-12-17/18 的 FSM 集成实验（已回退，仅记录）

- 曾在 FSM 里加 `P3STAIR` 状态 + 自动接管：**台阶 B/C（宽 1.6 m）14/14 场景通过**（起点 -10.35/-11.2/-12.2、yaw ±10°、慢速 0.44、顶停后 FACTORY_STAND 站稳；备选 U10a 也能爬）；**实验室楼梯（1.2 m 宽）OOD**（规范起点掉 4/8，加横向/航向修正无效）；石阶 OOD；`--no-p3-stair` 回退 v449 也验证过。
- 因用户"先不替换"，**该集成代码已从 `as2w_fsm.py`/`tests/` 删除**（历史见本次开发记录/工作区备份），只保留本存档与独立探针。
- 后续要接入时：按 `README.md` 的合同（ONNX=最终动作，腿 EMA 0.6/轮 cap ±0.5814/clip ±100 已烘入图；只做 Option A → 腿 `STAND+0.25a` kp55/kd2、轮 `10a` rad/s kp0/kd2；obs 486=6×81；settle 30 步再 0.32 m/s）实现；auto 只在宽 ≥1.6 m 的楼梯（`flightB`/`flightC` 与新加 `wide_stair`/`long_stair`）上启用，实验室 1.2 m 与石阶继续 v449。

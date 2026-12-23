# W2.1 统一学生阶段报告（当前最佳 soup75；未完成）

日期：2026-12-23
范围：W2.1 单一 HIM-342 统一学生（平地 + 上楼梯），SIM_ONLY
状态：**未完成**；当前最佳 soup75 **不作候选**；不得用于真机/部署

## 1. 当前最佳：soup75

- 结构：**单一 Actor**（flat5 与 flat6 两个同源细调学生的 actor 权重插值 α=0.75，非推理 ensemble）；estimator 冻结，同一 init `w2_bc2_alt3`；无地形标签、无外部路由、无接触/世界坐标输入。
- 单一 ONNX：`checks/w2_soup_75/export/policy.onnx`；checkpoint `ckpt/w2_soup_75/model.pt`。
- 严格平地门（W1 原门）：**9/9**（`axes_tracking, axes_stop, knee_axes, zero, straight, rolling, local_roll, stop, knee_x` 全通过）。
- 步态门（W1 原门）：**12/15**；失败 `vx_pos, wz_neg_02, wz_pos`（均为 G3 swing/G2 thigh/G6 slip 相关；距 W2-BC0 13/15 差 1 项）。
- 楼梯（F160，6 seeds）：**lab/long × vx .45/.6/1.0/1.2 全 6/6**；自身零指令到顶 `.45` 全 6/6。
- 共同 F160 平地 5 工况：**30/30**；vx 跟踪误差 0.0403。
- 包装：相对 yaw heading + 到顶 FACTORY_STAND；**完整过渡/登顶恢复/停车未闭环**。

## 2. 阶段历史（关键节点）

| 阶段 | 严格门 | 步态门 | 楼梯 | 备注 |
|---|---:|---:|---|---|
| W2-BC0 | 9/9 | 13/15 | — | 平地基线，保留 |
| W2-BC1 | 7/9 | 6/15 | 0/6 | 双教师标签冲突 |
| W2-DAG1 | 8/9 | 7/15 | 0/6 | approach 失败 |
| W2-BC2 alt | 8/9 | 9/15 | lab .6+ / long .6 部分 | 首次上行 |
| W2-BC2 alt2 | 9/9 | 7/15 | .45 1/6 | — |
| W2-BC2 alt3 | 9/9 | 8/15 | .45 2/6 | DAG2 前身 |
| W2-DAG2 | 2/9 | 6/15 | lab 全 6/6；long .45 4/6 | 楼梯接近完成、平地崩 |
| DAG2 flat4 | 2/9 | 7/15 | 全 6/6 | 平地比例不足 |
| DAG2 anchor/anchor4 | 2/9 | 11/15 | lab 全 6/6；long .45 5/6/6/6 | 未能恢复严格门 |
| DAG2 freeze | 未跑 | 未跑 | 0/6 | 过于受限 |
| climb-only | 8/9 | 10/15 | lab 全 6/6；long .45 4/6 | 去 DAG2 approach 恢复平地 |
| climb-flat6 | 9/9 | 9/15 | lab 全 6/6；long .45 6/6、.6 5/6 | 严格门恢复 |
| climb-flat5 | 9/9 | 12/15 | long .45 1/6、.6 4/6 | 平地最佳、long 崩 |
| soup25/50 | 8/9 / 9/9 | 10/15 / 10/15 | 部分/全 6/6 | — |
| **soup75** | **9/9** | **12/15** | **全 6/6** | **当前最佳** |
| BC0+flat6 soup | 5/9 | 3/15 | 0/6 | 失败 |
| soup75+BC0 20%/10% | 7/9 / — | 6/15 / 9/15 | 0/6 / 0/6 | BC0 混合路线排除 |
| soup75 微调 | 7/9 | 10/15 | long .45 4/6 | 失败 |
| flat5+anchor4 | 9/9 | 11/15 | long .6 4/6 | 未超 soup75 |
| W2-DAG3 | 7/9 | 10/15 | long .45 5/6 | soup75 rollout，未超 soup75 |

## 3. 关键结论（回答 W2 问题）

- **平地能力保留多少**：soup75 严格 9/9（W2-BC0 9/9），步态 12/15（BC0 13/15）；共同 F160 30/30。
- **上楼能力保留多少**：soup75 lab/long × .45/.6/1.0/1.2 全 6/6；无失败 seed。
- **不同接近速度能否自然爬升**：原 DAG2 aim 的 `.45` 冲突已由 K1012 label/学生状态与 soup 权重解决；soup75 全速度 6/6。但 approach 状态本身仍依赖 alt/alt45 的 teacher approach；完全去 approach（full-climb）楼梯 0/6。
- **是否误抬腿/零速蠕行**：严格门 `zero` 通过、`axes_stop` 通过；未单独做“误抬腿/零速蠕行”专项统计，需补。
- **是否单一 Actor**：是（soup75 为单一 Actor 权重插值；无推理 ensemble、无路由）。
- **限制来自容量/观测/教师冲突/训练方法**：当前证据指向 **训练方法/数据冲突**：DAG2 approach 标签导致平地崩；BC0 混合/微调破坏楼梯；单纯加平地/加 anchor 不能同时恢复步态 13/15 与楼梯全 6/6。不能排除容量/观测限制，但尚未证明。
- **是否具备 Critic 预训练和 PPO 条件**：**否**；Critic 未独立预训练，soup75 是监督/插值产物；PPO 条件未建立。
- **W2.1 完成度**：未完成。步态 12/15（目标 ≥13/15）；完整过渡/登顶恢复/停车未闭环；W2-DAG3 未改善；W2.2 Critic/PPO 未开始。

## 4. 仍未完成

1. 步态 13/15：soup75 12/15 仍差 1 项；已尝试 soup α（25/50/75/85/90）、BC0 混合（20%/10%）、soup75 微调、flat5 anchor4、DAG3、hard .5、gait-targeted、swing0、flat 10x、零速数据、PPO 60（W1 flat）等，均未超过 12/15。
2. 完整过渡/到顶 stand/stop：soup75 已补评（191/192）；最终候选上需复核。
3. stones 已用 5.5–6.5s drive 复核为 **6/6**（原 0/6 是过冲 artifact）；wide 已用 9.0s drive 复核为 **6/6**（原 0/6 是 6.1s 过短 artifact）；flightB（1/6）、flightC（学生 0–1/6，教师 4–5/6）仍是真实缺口；K1012 教师 wide 6/6（9.0s）、stones 6/6（5.5–6.5s）、flightB 1/6、flightC 4–5/6；F160 冻结教师 flightB 0–1/6、flightC 4–5/6；整个 F160 教师家族仅 flightC 部分覆盖，flightB 仍缺。10 级/360° 坡面、双仿真器、90% 安全审计未做。
4. W2.2 Critic 预训练/PPO；W2-PR 候选。
5. 误抬腿/零速蠕行专项统计：soup75 knee_pct=0（无膝部误抬腿）；但零速 end_speed 0.016–0.019、brake_drift 0.058–0.067（BC0 0.022–0.039），停车蠕行明显退化，需修复。C5–C8 交付清单。


## 4b. 教师能力矩阵（W2.1 受限的根本原因）

| 场景 | K1012 m20 | F160 冻结 | soup75（学生） |
|---|---|---|---|
| lab/long 楼梯 | 6/6 | 6/6 | 6/6 |
| stones（5.5–6.5s） | 6/6 | 6/6 | 6/6 |
| wide（9.0s） | 6/6 | 6/6 | 6/6 |
| flightB | 1/6 | 0–1/6 | 1/6 |
| flightC | 4–5/6 | 4–5/6 | 0–1/6 |
| 第二仿真器 1.8m stairs/down | 0/2 / 0/2 | — | 0/2 / 0/2 |

- 结论：W2.1 的剩余缺口（flightB、flightC、1.8m 第二仿真器）在**教师侧就不成立**（K1012/F160 同样 0–1/6 或 4–5/6）；只改学生无法闭环。
- flightC 学生 0–1/6 但教师 4–5/6：可用教师数据补，但已证实会破坏步态/long 楼梯。
- 1.8m 第二仿真器：K1012 也 0/2；需更高的教师/数据，不能由当前 K1012 提供。


## 4c. 步态 13/15 的关键结果与合并失败（W2.1 现状）

- **fc_top**（soup75 + flightC top+top_stand，去掉 approach）：**步态 13/15**（首次达标，只差 `vx_pos, wz_neg_02`），lab 全 6/6；但严格平地门 8/9、long `.45/.6` 4/6。
- 13/15 需要 flightC 的 **top + top_stand 两者**：仅 top 11/15、仅 top_stand 9/15。
- 合并 fc_top（13/15）与 soup75（9/9、12/15、long 6/6）已尝试并全部失败：
  - 权重插值 α=0.25/0.50/0.75 → 步态 9–10/15；
  - fc_top init + soup75 数据 → 7/9、11/15；
  - soup75+fc_top + climb 2x/3x → 11/15、12/15（strict 7/9）；
  - soup75+fc_top + anchor 4.0 → 11/15；
  - soup75+fc_top+climb3x+anchor4 → 8/9、12/15；
  - fc_top + 仅 flat → 楼梯 0/6；
  - fc_top + 仅 climb → 训练发散。
- 当前：soup75（9/9、12/15、long 6/6）仍是最佳平衡；fc_top 是单独的 13/15 结果；两者均不满足统一候选（严格、步态、long、flightB/C、双仿真器、creep 未全过）。

## 5. 约束

全程 SIM_ONLY；未修改教师权重（K1012 m20 原始 PT 未改，仅复制/导出）；未覆盖旧 run；未触碰 `flatSlope454a`；未做真机/DDS/LowCmd/publisher/release；未用私有地形标签或人工路由伪造统一策略；原验收门未放宽。

## 6. 证据

- W2-DAG2 报告：`reports/w2_1/REPORT_W2_1_DAG2.md`（含全部 soup/DAG3/climb 复跑命令）。
- W2.0 审计：`reports/w2_0/REPORT_W2_0_CONTRACT_AUDIT.md`、`teacher_contract_diff.json`、`unified_contract_v1.json`。
- 当前最佳评估：`reports/w2_1/w2_soup_75_eval.csv`；ONNX `checks/w2_soup_75/export/policy.onnx`。
- 目标：W2.1 未完成；不得标记 complete；soup75 不作候选。

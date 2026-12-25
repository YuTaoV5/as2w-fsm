# 交付包：`w3L_3500`（W3.2-long 4096×6000，checkpoint 3500）

> 交付日期 2026-12-25（上午，打包时快照）；SIM_ONLY；**checkpoint-only 交付候选，非最终验收、不自动晋级**；最终验收仍是 W3.4 `w3a_10000`。

## 1 模型身份与哈希
| 项 | 值 |
|---|---|
| tag / arm | `w3L_3500` / `w3L`（W3.2-long 长跑，4096 envs × 6000 iters；checkpoint @ 3500） |
| model.pt | `weights/model_3500.pt` — SHA `0075be5d2729277b96d3c23860a1c698fba414ab71e336b1032e3c0d3edba49b`（2311989 B；`model_state_dict`+`iter`） |
| policy.onnx | `weights/policy.onnx` — SHA `bc5edeed2a522e9fb5eb7cbdd619f5a3344a593f1fccfad09ee3ea9627696431`（1067035 B；ONNX↔torch parity max abs err 见 export.log） |
| manifest | `weights/manifest`（model.pt + ONNX SHA；原绝对路径见文件） |
| config | `weights/config_3500.json`（4096 envs/21 steps/6000 target/seed 619/actor_lr 1e-6/critic_lr 1e-4/w_soup 100/std .01/workers 16/torch 6/no_guard/long_run；anchor/parent `dc8ef824…`；critic `ff7a3cd6…`；W32 weights；base+down fix；无 Hf/w26） |
| 训练曲线 | `weights/train_log.json`（前 3500 条；完整 run 记录在源 workspace `w3_r05/ckpt/w3L/train_log.json`） |
| 训练来源 | `w3_r05` long run（00:59:49 起）；**init/behavior anchor = `w3a_200`**（W3.1 last-good；`reference/`）；**critic = w3b_critic model_100**（W3.2 环境 100/519；20-lane warm gate PASS：overall .97790/lane_min .81017/full .93167；`code/train/`） |
| 训练配方 | 4096 envs × 21 steps；seed 619；actor_lr 1e-6；critic_lr 1e-4；w_soup 100（anchor w3a_200）；std 0.01；gamma .99/lam .95/clip .1/kl .005/epochs 4/mb 4；**W3.2 课程**（20 lane、down_12/16、flat 场景偏置、up 0.30–0.65/±15°/±0.20/1.0–2.5m、slope forward/cross/reverse、rough 0.30–0.55）；**base W3Reward + down process_good 修正；无新 shaping**（无 Hf/Hr/P/AH/AR/D/S2/F2）；训练期间无评估/无 stage_guard。 |

## 2 评估结果（`eval/`；oldgate + 480 探针 + old-eval/60 组/current critic EV）
- **HOLD 检查：无 HOLD**（60 组 **60/60、240 动作、120 对、缺 0/0**；`eval/reports/missing_actions.csv` 为 header-only，真实缺失 0/0；无 flat fall；无 macro 2×；two_bad=false；warm 初始 PASS；哈希/证据链一致）。**本 checkpoint 为完整点，可作交付候选**。
- **旧门（W2.6 正式门对比；checkpoint-only）**：strict **7** / gait **8** / lab 24 / long 23 / wide 12 / stones 12 / zero 12 / cone 160 / stairs 12 / rc4 4 / rc_climb 6 / stairs_fwd 0 / down_fwd 0；**formal 失败：strict, gait, long**；continue floors：strict=7<8、gait=8<11 告警。
- **旧评测**：flat210 **179/210**（fall 0；mixedR 2/6、fwd80 0/6、rotL 3、swp40 6/6、rotR 18）；A108 **107**（10 级 36/36、20 级 71/72；fall 0/side 1/outside 16）；B108 **106**（fall 0/side 2；断言过）；坡面 **160/1/42**（fwd/rev/iso）；60 组 **60/60、240 动作、缺 0/0**。
- **四腿（W2.6 目标）**：**1/10 通过**（通过：rear gapR=2.018≤2.15）；未达：FL H=26.94>25、RL H=4.36<6、front gapH=11.645>11.4、rear gapH=12.093>10.2、front gapR=4.724>4.45、front D=9.005>8.4、rear D=9.17>7.95、FR peakX=-3.30<-1.5、FR R=2.93<3.5；Hf 48/60，Hr 59/60（逐项明细见 `eval/reports/balance_summary.json`、`eval/reports/leg_metrics.csv`，事件见 `eval/STAGE_3500_EVIDENCE.md`）。
- **480 局 W3.2 探针**：**480 局、falls 167（34.8%）、weighted 0.2254**；macro：flat 0/24（w 0.0000）、up 64/192（w 0.3232）、down 72/96（w 0.8000）、slope 31/120（w 0.2584）、rough 0/48（w 0.0000）；**无 flat fall、无 2× 触发**（阈值 weighted：flat 0/up .9066/down 1.0/slope .55/rough .2084/overall .5242；W3.2.0 基线 overall .2621）。
- **Critic EV（分列）**：
  - 初始 critic（w3b_critic，复用；`eval/w3_ev.json`）：warm .97790 / lane_min .81017（flat）/ flat .81017 / full .93167 / full_flat .17938——**不是当前权重 EV**。
  - **当前 PPO 权重 critic EV**（`eval/current_critic_ev_3500.json`；ckpt `model_3500.pt` `0075be5d2729…`）：warm **0.98211** / lane_min **0.27085**（最低：rough_stones=0.271, flat=0.725, slope_05=0.914）/ flat 0.72544 / full **0.95772** / full_flat 0.31097 / full_lane_min 0.31097。
- **warnings（均非 HOLD）**：formal_gate_fail:strict,gait,long; continue_floor_alarm:strict=7<8,gait=8<11; four_leg_targets_not_met:FL_H_le25,RL_H_ge6,front_gapH_le11_4,rear_gapH_le10_2,front_gapR_le4_45,front_D_le8_4,rear_D_le7_95,FR_peakX_ge_minus1_5,FR_R_ge3_5; current_critic_warm_lane_min_low:0.2709。
- **结论/定位**：**定位：A108/B/probe 最强备选**（性能上限高，但均衡性弱于 2000）。A108 107、B 106、probe weighted .2254、rough 0/48 为亮点；代价：**gait 8**、long 23、strict 7、slope 160、**outside=16（速度覆盖外，非空间越界：20 级 .32 实测 approach<0.30；20/.32 24/24 pass）**、current critic rough_stones .271（warning）。

## 3 相对参照（简要；详见 `eval/summary/w3_summary.json`、`eval/STAGE_3500_EVIDENCE.md`、gait-audit `eval/guards/harvest_3500.json`）
| 指标 | **w3L_3500** | w3L_2000 | w3L_3000 | w3a_200（参考） | C2（参考） |
|---|---:|---:|---:|---:|---:|
| flat210 | 179 | 179 | 178 | 175 | 178 |
| A108 | 107 | 105 | 101 | 88 | 87 |
| B108 | 106 | 103 | 96 | 92 | 86 |
| 坡面 fwd/rev/iso | 160/1/42 | 167/0/41 | 165/1/42 | 152/1/39 | 152/0/36 |
| 旧门 formal 失败 | strict, gait, long | strict,gait | strict,gait,stairs | strict,long,zero,cone | strict,gait,long,zero,cone |
| 探针 weighted | 0.2254 | .2350 | .2580 | （W3.1 18-lane .1834，不可直接比） | （W3.2 20-lane .2705） |
| current EV lane_min | 0.2709 | .7220 | .6454 | 初始 .8102 | — |
> 注：`w3a_200` 的 flat/A108/B/slope 旧评测与 C2 可直接对照；W3 探针因 lane 集不同（W3.1 18 lane vs W3.2 20 lane）不可直接比。`w3L_3250` 因**真实 60 组缺失（seed5/L3/FL）HOLD**，不作为候选（见 `eval/summary/w3_process_monitor.json`）；`w3L_3500` 亦为完整无 HOLD 强备选（A108 107/B 106/probe .2254；gait8/outside16/current rough_stones .271）。

## 4 使用方式
- **ONNX（部署/推理）**：`weights/policy.onnx`；输入 `obs` (1,342)（6×57 history；具体观测构造见 `code/train/w3_env.py` / `w2_3_env.py`）；输出 `actions` 16；策略 50 Hz（物理 200 Hz，4 substeps）。动作映射：`leg = default + 0.25 * clip(a[:12], ±100)`；轮 `wh[12:] = 10.0 * clip(a[12:], ±100)`；`clip ±100`；`std` 仅训练用（推理用均值/分布均值；export 已 bake 策略）。`weights/export.json` 为导出时契约/校验信息（含历史上游偏差说明；本交付以 `code/train/w3_contract.json` 与 `W3_LONG_PLAN.md` 为准）。
- **Torch**：`torch.load('weights/model_3500.pt', map_location='cpu', weights_only=False)` → `model_state_dict`（30 tensors；actor/critic/estimator/std）。需配套 `code/train/` 的网络定义/观测构造；仅作审计/继续训练用。
- **独立复评（在源 workspace）**：`cd w3_eval_r05 && ./eval_one.sh 3500`（若已有 `runs/w3L_3500` 需先归档；约 8–10 min）；或按 `code/eval/README.md` 手工。重新评估前请核对 `SHA256SUMS.txt`。
- **SHA 校验**：`cd w3L_3500 && sha256sum -c SHA256SUMS.txt`（本包已校；见顶层 `MANIFEST.json`）。`reference/` 与 `code/` 为共享快照；`eval/` 为 3500 点专属证据。

## 5 限制与风险（必须随包阅读）
- **非最终验收**：W3.2-long 是候选产出；最终验收仍按合同在 W3.4 `w3a_10000` 全量（W2.6 正式门 strict≥9/gait≥12/... + flat≥178 且改善 + A108≥87 + 60/60 + 四腿/新门 + 当前权重分场景 EV + B/slope/480 + 无 seed 选择/放宽）。**本包不构成旧门 formal 通过、不自动晋级。**
- **formal 未过**：strict, gait, long（knee_x 等）；continue 告警见上；四腿 9/10 未达；rough/down/up 等 OOD 与 current critic 风险见 warnings。
- **3250 HOLD**：`w3L_3250` 真实缺 1 action（seed5/L3/FL）→ HOLD，不作候选；评估 writer 的真实缺失行字段 bug 已修（`analyze_balance` 动态 field union）；`w3_summary` rollback 逻辑已修（HOLD 不计 last_good）。
- **`outside` 口径**：`stairs_A.csv outside` = W2.6 速度覆盖外（20 级 trial 实测 approach <0.30 或 ≥0.80），**不是侧偏/空间越界**；3500 outside=16 全为 20/.32 measured <0.30（20/.32 仍 24/24 pass；y_abs_max≤.694）；2000 outside=0。
- **current critic EV**：`rough_stones` 等 lane 的 warm 价值可低（2000 .722 贴线；3500 .271 偏低）；与 policy probe 可背离；仅 warning，不 HOLD，但不能据此宣称 critic 已好。
- **交付范围**：`rich/`（60 组 200Hz 原始 npz，~10MB/点）未纳入本包以控体积；在源 workspace `w3_eval_r05/runs/w3L_3500/rich/` 可查。`vendor/eval_vx11` 未纳入（见 `code/README.md`）。
- **SIM_ONLY**：模型仅在 MuJoCo 仿真训练/评估；**未做真机、DDS、LowCmd、发布/部署验证**；不得直接用于真机部署或对外宣称已验证，任何真机/部署需另行审批与测试。
- **no seed selection / no relaxation**：未筛 seed；未放宽任何门/阈值/场景/缺动作规则；不改旧 run/w2_6/W1/r01/r02。

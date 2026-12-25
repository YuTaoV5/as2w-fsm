# W3.2-r07 LOW-SPEED STAIR SPECIAL（2026-12-25；用户：基于 6000 开低速楼梯专项）

## 用户决定（2026-12-25 下午）
- **基于 6000 开低速楼梯专项**；方案：**课程 + 低速台阶速度奖励 + 锚定 4000**（用户选推荐）；**直接 2000 轮到 8000，测 7000 + 7500 + 8000**。
- 新版本 `w3_r07`，arm `w3N`，tag `w3N_<it>`（7000/7500/8000 评估；6250..6750/7250/7750 只核权重）；**保持 r06 no-clamp**（world 7b609ff6、wheel_ctrlrange 1000、torque ±15 N·m）；**4000 部署包不变**。

## 设计动机（6000 根因）
- 6000：flat 184/probe .2017/up .2733/down .729/full_flat .3935 好；但 A108 73（10 24/36、20 49/72；fall0/side0/**timeout35**、outside24）、B 72（timeout35）、oldgate stairs 0/gait 4/strict 5。
- 根因：低速 0.32 m/s 上台阶**太慢超时**（10 级 .32 0/12、20 级 1/24；.45/.60 全过），非摔/非侧偏；训练中 up 低速命令占比仅 ~15%（W32 0.30–0.65 均匀）、缺低速上台阶前向速度激励；台阶/步态自 4500 起漂移。
- 专项：**课程**让低速上台阶/低速平地样本变多；**奖励**给低速上台阶前向速度小激励；**行为锚定 4000**（stair12/gait11/strict7/A105/B99）拉回台阶/步态习惯，同时 init=6000 保留 flat/probe 优势。

## 变更（相对 r06；除 LSS 外其余不变）
1. **init / anchor**：`--ckpt`=init=`w3M_6000`（model `83eea66a…`；actor+critic+estimator+std）；`--soup`=behavior anchor=`w3L_4000`（`d74ef955…`；冻结）；`parent_sha256`=init 6000；`anchor_sha256`=4000；无 init==anchor 强制；`soup_loss=w_soup*MSE(π_mean, π_anchor_mean)`（w_soup=100；初值 soup_mse≈1.2e-4）；estimator 冻结在 init（6000）值，保存时断言。
2. **课程 W32_LSS（仅训练）**：`w3_lanes.py` 新增 `W32_LSS`/`LANE_W_LSS`；**W32/LANE_W_W32 完全不变**（eval 复用 r06 基线/refs）。
   - up：低速分支概率 .70（up_16/up_long .80）；低速 cmd ∈[0.28,0.36]；非低速分支用 `up_cmd_high=(0.36,0.65)`（不重叠 → 实际低速占比 ≈70%/80%；audit：up_08 .713、up_16/up_long .817）；其余 up 范围不变（up_dist 1.0–2.5、lat .20、ang 15°、settle 15）。
   - 权重：flat .30；up .30（up_08 .04、up_12 .04、up_16 .07、up_20 .03、up_t45 .02、up_t60 .02、up_long .06、up_n3 .02）；down .08；slope .24；rough .08（和=1）。
   - flat：40% 低速计划（`_flat_low_plan`：停/零 20%、±vx 直线 0.20–0.40 55%、小转 vx+wz .30–.60 15%、小侧移 vx+vy .10–.25 10%；60% 单段/40% 两段；两段 35% 插零段）；其余 60% 仍原 W32 场景偏置。audit：flat low_any 0.09→0.387、low_straight 0.033→0.27、zero ~0.18。
   - 其它（down/slope/rough/up 高速度/其余）与 r06 相同。
3. **奖励 LSS（仅训练；up lane 且 0.05<cmd[0]≤0.42）**：`+LSS_VEL_W*clip(vx/0.32, 0, 1.2)` 每步，`LSS_VEL_W=0.10`；`w3_reward.py`；**gated by `lss_enabled`**（W3Env 从 ranges.lss_enabled 设；W32_LSS=True；W32 无 key→False）。其余奖励/观测/动作/终止不变。audit probes：up cmd .32 vx .32 → .10；vx .16→.05；vx .6→.12；vx0→0；cmd .42→.10；.43/.50→0；up_long/up_08→.10；flat/down/slope/rough→0；disabled→0。
4. **eval 不变性（audit `reports/lss_audit.json`）**：r07 W32 默认 env vs r06 W32（6 lane×40 步随机动作）：obs/crit/reward/done/cur_cmd 全等（`traces_equal=true`, 0 diffs）；W32 无 flat_low_p key 时**不消费 RNG**（已修）；W1 old-gate 不变。→ **r06 的 no-clamp baseline/2×、C2/w3a_200/w3L_4000 refs 直接复用**。
5. **unchanged**：world 7b609ff6；no-clamp 合同/1000/±15；down 修复；base W3Reward 其余；obs 342/crit 262/16 actions/50Hz/200Hz；seed 619；actor 1e-6/critic 1e-4/w_soup 100/std .01；4096×21；16 workers/6 torch；no_guard/no eval during run。

## 训练安排
- **6000→8000，2000 iters**（`--start-iter 6000`；global it 6001..8000）；save+ONNX **6250,6500,6750,7000,7250,7500,7750,8000**；`ckpt/w3N/model_<it>.pt`、`ckpt/w3N_<it>/export/policy.onnx`、`config_<it>.json`、`train_log.json`；TB **6012 = w3_r07/tb**；`--no-guard`；单队列；预计 ~8–10s/iter → 4.5–5.5h。
- **评估（w3_eval_r07；tag `w3N_<it>`；no-clamp；W32；仅）**：**7000、7500、8000**（落盘后 nice10/workers1/probe2；训练继续；6250..6750/7250/7750 只核权重）。初始 critic=**6000 critic**（on r06 env：warm .98170/min .53617 rough/flat .75595/full .95868/full_flat .39352）；**initial_critic_warm_gate=false（仅 rough_stones .536）→ continuation waiver A（记录、不放宽）**；w3b 仅 referee。
- **two_bad 口径（正式裁定）**：r07 为 r06 延续；**评估序列含前序完整点 6000**（A108 73<77、flat 184）；即 `evaluated_order=[6000,7000,7500,8000]`：**7000 A108<77 → 连续两点 → two_bad HOLD**；若 7000≥77 则重置；7500/8000 按连续规则。规则不放宽。
- **目标（专项目标，不是放宽）**：A108≥95、B≥90、oldgate stairs≥12/gait≥11/strict≥7、flat≥179、probe≤.235、current lane_min≥.70、无 HOLD；且不严重损失 flat/probe/legacy；达目标才可作候选（仍不自动晋级；部署仍 4000，除非用户另行决定）。
- HOLD 规则照旧：60 组真实缺失/flat fall/新 2×（r06 no-clamp baseline）/two_bad（含 prior 6000）/新 critic warm fail/非有限/哈希；warnings 照旧；final 仍 W3.4 `w3a_10000`；4000 部署包 `aa132ac1…` 不变；不筛 seed/不放宽。
- 治理：meas-audit `w3_contract_guard_r07_20261225`；gait-audit `w3_acceptance_guard_r07_20261225`（设计/LSS/eval 不变/权重/7000/7500/8000 独立复核）；eval-harness `w3_eval_r07`；Lead 启动/监控/汇报。

## 追加：Q2 步态要求（用户 2026-12-25 16:31）——楼梯训练要对角步态左右对称，右腿也要迈新台阶
- **动机（W2.5 步态审计）**：楼梯上左前轮反复高抬/重砸、右前腿不主动前迈、左后腿拖行；需对角步态左右对称、右腿也迈新台阶。
- **Q2 奖励（仅训练；`q2_enabled` gate；仅 up 台阶 lane；W32 eval off；与 LSS/base 叠加）**：`w3_r07/tools/w3_reward.py` 纯函数 `q2_terms` + `W3Reward._q2`；4 腿顺序 FL,FR,RL,RR；每步：
  - 对角支撑奖励 `diag_bonus=+0.020`（FL+RR 或 FR+RL 支撑且对侧对角不支撑）；同轴惩罚 `same_axle_pen=-0.020`（FL+FR 或 RL+RR 支撑）；
  - 对角切换 `trot_flip=+0.050`（支撑对 FL+RR ↔ FR+RL 翻转；序列测试 8 步 3 次翻转=3）；
  - **右腿新台阶** `right_riser=+0.060*(Δb_FR+Δb_RR)`；**左右成对迈** `pair_riser=+0.060*(min(Δb_FL,Δb_FR)+min(Δb_RL,Δb_RR))`；
  - 左右台阶进度差 `lr_mismatch=-0.050*(max(0,|b_FL-b_FR|-0.5)+max(0,|b_RL-b_RR|-0.5))`；
  - 左右负载均衡 `load_bal=-0.080*(|ema_FL-ema_FR|+|ema_RL-ema_RR|)`（ema α=.02）；
  - 单腿抬过高 `lift_excess=-0.100*Σ max(0, z_l-((b_l+1)h+R)-0.10)`（相对下一级台阶；抑制左前轮高抬）。
  - 单元测试（`reports/q2_audit.json`）：对角 +.0168；同轴 −.02；翻转 +.0668；仅右腿 +.07（含进度差 −.05）；左右同时 +.24；仅左腿 −.05；高抬 −.01；超 0.5 级差 −.10；8 步交替 3 次翻转；W32 off / W32_LSS on；仅 up 有 q2_last（flat/down/slope/rough 空）。
- **Q2 评估指标（w3_eval_r07 + gait-audit 独立复核；对 4000/6000/7000/7500/8000）**：A108 风格 10/20 级台阶（.32/.45/.60）与 up 探针：逐腿新台阶数（FL/FR/RL/RR）、右腿占新台阶比例、左右进度差 |FL−FR|/|RL−RR|、对角支撑占比与切换次数、单腿抬高超限（尤其左前）、腿负载左右差；目标：右腿新台阶明显增加、左右差减少、对角支撑占比提高，同时 A108/B/台阶/步态/严格恢复且 flat/probe/current 不崩。
- **Q2 不变项**：W32/LANE_W_W32 与 r06 完全相同（eval 不变性 re-audit traces_equal=true）；旧门 formal 门限/目标/final 不变；4000 部署包不变；不筛 seed/不放宽/不自动晋级。

## Q2 状态修复（attempt2→attempt3，16:34）
- 初版 `W3Reward.step()` 误复制了 reset 的 Q2 状态清零（每步 prev_best/ema/prev_diag/q2_last 归零）→ 已删除 step 内 4 行；状态只在 `reset()` 初始化、`_q2()` 跨步持久更新。
- 新增 `q2_audit.py` 状态回归：s1 对角(FL+RR)→prev_diag=1；s2 切 FR+RL→flip .05+right_riser .12+mismatch −.05；s3 同 best→无重复 riser、EMA 累积；s4 双腿同时新 riser→right .12+pair .12+flip .05；真实 env 12 步：W32_LSS ema>0、prev_best==wheel_best、q2_last 保留；W32 全 0/空。全部 PASS。
- attempt1（无 Q2）与 attempt2（Q2 状态 bug，无 checkpoint）归档 `w3_r07/archive/`；attempt3 为生效版。

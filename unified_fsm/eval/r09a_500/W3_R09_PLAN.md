# W3.2-r09 RECOVERY（两阶段）— 计划（2026-12-26 02:05 用户选“1”）

## 决定与依据
- 用户 02:05 选方案 1：按三位专家（合同/奖励/失败慢放）+ 独立复核结论开 **r09 两阶段**（Stage A 500 → 评测 → Stage B 再 700 → 评测；Stage A 500 + Stage B 700）。
- r08 归档结论：250 官方唯一评测 = HOLD `flat_fall_review`；500=101/108、750=77/108、1000=72/108（A108 只读诊断；750/1000 因前腿原地刨地卡死；1000 慢速 .32 0/36）；r08 非候选、回滚 7500、4000 不变。
- 专家共识：先修“考卷”与奖励洞（卡住不摔/无进度超时；Q3 误罚；Q4 flat/down 冲突；anchor 4000 在 down/rev/downhill 失败）；恢复 flat .30、Q3/Q4 Stage A 关、down/rev 先易后难、anchor 掩码、4096 envs、两阶段。

## Stage A（本次起跑；arm `w3Q`；`w3_r09`）
- **init = w3N_7500** (`77dbde1e…`)；anchor/soup = **w3L_4000** (`d74ef955…`)，**按场景掩码**：仅 flat/up/rough/down_06/slope forward+cross 计算 soup；down_08/12/16、slope reverse、downhill 不计（4000 在这些场景本身失败）。expected mask frac ≈ .834。
- **4096 envs × 21 steps × 500 iters**（run-local 1..500；save 250/500 + ONNX；workers 16 / torch 6；TB 6014；no-guard；lr 1e-6/1e-4；w_soup 100 掩码；seed 619；no-clamp）。
- **地形（LANE_W_R09A）**：flat .30 / up .24 / down .18 / slope .22 / rough .06。
  - up: up_08 .03, up_12 .03, up_16 .06, up_20 .02, up_t45 .015, up_t60 .015, up_long .05, up_n3 .02（LSS 低速 p .70/.80 保留）。
  - down: down_06 .08, down_08 .08, down_12 .019, down_16 .001（≈0；Stage B 再上 12/16）；训练起点拉近 `down_start=(2.0,2.3)`（距第一级 0.2–0.5m）；`down_cmd=(.24,.34)`。
  - slope: slope_05/10/15 .06 each、slope_20/25 .02 each；模式 forward .55 / cross .15 / reverse .30（**无 downhill**）；训练侧 `slope_heading_assist=True`（eval W32 无此键，不变）。
  - rough: stones .03 / bumps .03；flat_low_p .40 保留。
- **奖励**：Q3 **关**、Q4 **关**；LSS+Q2 保留；R09 新增（training-only，gated）：
  - up：LSS 泛化到全部 up（cmd>.42 加 `+0.10*clip(vx/max(.32,cmd),0,1.2)`）；**防卡死**：up 上 cmd>0.05 且 vx<0.10 → −0.10/step；vx<0.5*cmd 连续>8 tick → −0.05/step；站定不发车不再有正回报（audit：原地 r09 −0.014 vs r07 +0.129/step）。
  - down：下降进度 `+3.0*dz`（≥3 轮带载）；双后轮悬空且前轮带载：−0.05/step、>6 tick 再 −0.05、空中 tilt>18° −0.02*(tilt−18)；双后轮再落地（悬空≥3 tick）**+0.15**；下降区 vx<0.5*cmd 连续>8 tick −0.04/step；关闭 `process_bad`（r09 down only）。
  - slope：root 上升 `+3.0*dz`（≥3 轮带载）；downhill（Stage B）下降 `+2.5*(-dz)`。
- **评估（r09 eval，Stage A 仅 500）**：修 done-tick（pre-reset/丢末帧、pre-fall root）；down-special T=800；downhill 官方 10°/15°（20/25° 仅记录/stretch，不改判摔阈值）；flat probe n=48；A108 单列 v=.32 + timeout/stall，硬门 n10 .32 ≥10/12；Q3/Q4 Stage A 不做 verdict（可记录修正后诊断）；Q2（修正后）；two_bad prior 7500 好；initial critic=7500/延续豁免 A；HOLD 规则不变（flat fall、真缺 60 组、2×、two_bad、nonfinite 等）。
- **Stage A 目标**：无 HOLD；A108 ≥95 且 n10 .32 ≥10/12；B ≥90；stairs ≥12；flat ≥179；gait ≥11；strict ≥7；four-leg ≥2/10；current lane_min ≥.70；down_06 0 摔；down_08 探针摔 ≤50% 且 down-special h=.08 pass ≥50%；down_fwd ≥3/6；slope fwd ≥160、iso ≥36；rev ≥10%（Stretch ≥20%）；downhill 10/15 记录；Q2 verdict vs 7500。
- **门禁**：Stage A 500 HOLD 或 A108<95 或 n10 .32<10/12 → 停/报告，不进 Stage B；通过则 Stage B（init=w3Q_500）。
- **Stage B（暂定，待 A 通过再签）**：加 down_12/.16、rev 20/25、downhill 仅 10/15（`downhill_by_lane=['slope_10','slope_15']`）、Q4 仅 up（去重修正版）；4096×700（save 350/700；评 B700）；目标：down_12 部分/≥25%、down_16 部分、downhill 10/15 overall ≥50%（10°100%、15°≥94%）、rev ≥40%、flat≥179/gait≥11/strict≥7/A108≥95/current≥.70/no HOLD。
- **流程**：4000/7000/7500 refs 按 r09 协议重跑；eval 只允许 `w3Q_500`（Stage B 后 `w3Q_B700`）；r08/r07/r06/r05/4000 只读；不筛 seed/不放宽/不自动晋级；SIM_ONLY。

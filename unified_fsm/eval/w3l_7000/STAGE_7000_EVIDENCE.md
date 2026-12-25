# W3.2-r07 Q2/LSS stage 7000 (w3N_7000) evidence — 第一个 r07 评估点，2026-12-25 18:58

## 0 结论（先说）
- **HOLD：none**（`hold=[]`/`flags=[]`/`hold_reasons=[]`；60 组 **60/60/240/120/缺0**；flat **0 fall**；**无 2×**；**two_bad=false**——7000 A108 **108≥77** 重置 prior 6000 A108 73<77；waiver 行生效无 `warm_gate_fail`；`endpoint_qualified=true`/`accepted=true` 仅 checkpoint-only；`is_final=false`；last_good=w3N_7000）。
- **低速专项大幅恢复**：**A108 108/108**（n10 36/36、n20 72/72；fall0/side0/timeout0；**.32 全过**：10 级 12/12、20 级 24/24）；**B 108/108**（fall0/side0/timeout0）；**oldgate stairs 12**（6000=0）；**cone 171（最佳）**；**flat 177**（<178 warning；mixedR 6/6、fwd80 0、rotL4、swp40 6/6）；**slope 171/2/47**（fwd/iso 最佳）；probe **155/480 .2084**（up .2718、top **119 最佳**、slope .2334 最佳、down .80、rough 1/48）；current **.97641/.62327(rough)/.67951(flat)/.94690/full_flat .46683（最佳）**；Q2 diag/flips 回到 4000 水平（.284/32.3）、up 后肢高抬下降（RL/RR .848/.728→.568/.407）、负载差下降、new treads↑。
- **但仍未达 r07 目标/不作候选**：**strict 6<7、gait 6<11、flat 177<179、current lane_min .623<.70**（r07 targets: A108≥95✓、B≥90✓、stairs≥12✓、probe≤.235✓、no HOLD✓；gait/strict/flat/current ✗）；旧门 formal **strict 6<9、gait 6<12** 仍 fail；**knee_x False（6000 曾 True）**、flat9 6/9 fail axes_stop/zero/knee_x；**四腿 0/10**（gapR front 4.65>4.45、rear 2.185>2.15）；**rough 1 fall**（warning；baseline 0）；A108 outside17（低速覆盖偏差，非侧向；全 pass）；current **rough .623/flat .680 <.70**（warning）。**Q2 严格目标未达**（核心缺：progress diff 未降——因总进度大增；same-axle 未降；A108 lift_excess/FL lift 未降；右腿事件占比 50.0% 微升/持平；末级 50% 不单独判 OK）——如实标 **Q2 未达目标**，但 diag/flips/后肢高抬/负载差明显改善。
- **7 点评估**（18:43:07 启动；**RUN_W3_OK wall 823.31s**；含 Q2 121.7s；run SHA256SUMS OK；oldgate 219.6s、probe 81.1、stairs 37.9、flat 43.5、slope?、B 46.6、current EV 117.2）。**Q2 summary 首次失败**（`new_treads_sum` 为 dict 被 float()）→ 已修 `q2_summary_r07.py` `fed01d30…` 并重跑成功；`run_manifest` 保留 warning；不影响 Q2 原始数据（`q2/q2_metrics.json` 121.7s 正常）。
- **Q2 判读**：vs 6000：A108 right 事件/末级 49.96→**50.00%**、diag .206→**.284**、flips 23.4→**32.3**、new treads 12.2→**16.67**、posterior maxlift RL/RR .110/.140→.108/.118、load .294→**.250**；但 progress front/rear .226/.155→**.304/.219**（更多步数）、same .080→.086、exc 205→348、FL lift .222→.353。up：right 50.04→**50.06%**、diag .101→**.111**、flips 11.2→**12.9**、posterior lift RL/RR .848/.728→**.568/.407**、exc 487→483、FL lift .700→.722、load .123→**.112**、top 110→**119**。→ 方向部分正确（对角/切换/后肢高抬/负载/步数/低速），但 **progress/same-axle/FL lift 未达 Q2 目标**。
- 训练继续：r07 attempt3（16:34:25）；7000 已落盘（18:41）；**7500 ~20:30–20:50、8000 ~21:55–22:25**；仅 7000/7500/8000 评估；4000 部署包 `aa132ac1…` 不变；不筛 seed/不放宽/不晋级；final 仍 `w3a_10000`。

## 1 旧门（oldgate B + W1 legacy no-clamp）
- scores：**strict 6**、**gait 6**、lab 24、long 24、wide 12、stones 12、**zero 12**、**cone 171（最佳；4000=165/6000=167）**、**stairs 12**、rc4 4、rc_climb 6、stairs_fwd 0、down_fwd 0；failed **strict, gait**；continue **strict 6<8、gait 6<11**。
- **knee_pass=False**；flat9 **6/9** fail `axes_stop, zero, knee_x`（6000 knee_x True → 7000 回退）。gait **6/15** fail `vx_pos, vx_neg, vy_neg_02, wz_neg_02, wz_pos, mixed, mixed_pnp, mixed_npp, mixed_xb`（6000=4；4500=9；4000=11）。
- second25：rc_climb 6/6（5 fall+1 no fall）、stairs_fwd 0/6（6 fall）、down_fwd 0/6。
- **判读**：stairs 12 完全恢复（6000=0；4000=12）、cone 171 最佳、long/zero 保持；但 **strict 6（target≥7/formal≥9）与 gait 6（target≥11/formal≥12）仍未达标**，knee_x 回退、four-leg 0/10。

## 2 旧评测（no-clamp；W32；无 LSS/Q2）
- **A108 = 108/108**（n10 36/36、n20 72/72；fall 0、side 0、timeout 0；cmd10 .32 12/12、.45 12/12、.60 12/12；cmd20 .32 24/24、.45 24/24、.60 24/24；**outside 17**=20 级 approach<0.30 的低速覆盖偏差，非侧向；全 pass）。**6000=73、4500=105、4000=105** → 低速 .32 完全恢复且高/低速全过，唯一 r07 sample 中达 108/108。
- **B108 = 108/108**（b10 36、b20 72；fall 0、side 0、timeout 0；cmd20 .32 24/24、.45 24/24、.60 24/24）。6000=72、4500=97、4000=99。
- **flat210 = 177**（0 fall；fwd18/rev18/strafe24/rotate22/mixed29；**mixedR 6/6**、fwd80 0/6、rotL 4/6、swp40 6/6、rotR18；**<178 warning、<179 target**）；flat rmse .1226/.1016/.1446、zero .0474。
- **slope = 171/2/47**（fwd 171 最佳、rev 2、iso 47 最佳；clear135/conf36）；4000=165/2/44、6000=167/4/45。
- **60 组四腿：0/10 达标**（FL H 26.86>25、RL H 4.32<6、gapH 11.95/12.20、gapR 4.65/2.185、D 9.034/9.053、FR peakX −3.377、FR R 2.784<3.5；**仅 Hf 47/60、Hr 60/60**）；较 4500 2/10、6000 1/10 回退（gapR 双失守）。
- 60 组完整：**60/60 front/rear、240 actions、120 pairs、缺 0/0**（missing CSV 0 行；sentinel-aware）。

## 3 W3.2 no-clamp probe（480；baseline flat0/up .4000/down .80/slope .3084/rough0/overall .2571；2× .800/.1.0/.6168/.2084/.5142）
- overall **155/480（32.3%）、weighted .2084**（6000 .2017、4500 .2200、4000 .2392、baseline .2571）；**无 2× trigger、无 flat fall**；**rough 1/48 (.021) → rough_above_baseline warning（非 HOLD；threshold .2084 未触发）**。
- macro weighted（falls）：flat **0/24**；up **54/192=.2718（top 119/192 最佳；up_08 15/up_12 21/up_16 23/up_20 15/up_long 20）**；down **72/96=.80（bottom 18）**；slope **28/120=.2334（最佳；slope_20/25 分布）**；rough **1/48=.021**（cleared 42/48）。
- up 探针 top 119（4000=109/6000=110/4500=117）、down bottom 18（6000=9/4000=18）、rough cleared 42（6000=32/4000=41）。

## 4 当前权重 critic EV（`current_critic_ev_7000.json`；独立 w3_critic_eval_r07 on ckpt/w3N/model_7000.pt；W32 no-LSS）
- warm **.97641** / lane_min **.62327（rough_stones）** / flat **.67951（<.70）**；full **.94690** / full_flat **.46683（最佳；4000 .3315/6000 .3935）** / full_lane_min .46683；weakest warm rough_stones .623、flat .680、rough_bumps .920、down_06 .946、up_t60 .964；full 最弱 flat .467、down_06 .722、up_n3 .835、rough_stones .865。
- vs 6000 current：warm .98170→.97641（降）、rough_stones .536→**.623**（升）、flat .756→**.680**（降）、full .9587→.9469（降）、full_flat .3935→**.4668**（升）；**rough 与 flat 均<.70 → current_critic_warm_lane_min_low warning**（非 HOLD）。
- 初始 critic（w3M_6000）：warm .98170/min .53617/flat .75595/full .95868/full_flat .39352；`initial_critic_warm_gate=false`；waiver A 记录（WARM_GATE_RULING；rough_stones .53617<.70）。

## 5 Q2 步态指标（4000 ref / 6000 / 7000；独立 eval-harness；详见 `reports/q2_metrics_r07.md`）
| 指标 | 4000 ref | 6000 | **7000** |
|---|---|---|---|
| A108 pass/timeout | 105/0 | 73/35 | **108/0** |
| A108 new treads FL/FR/RL/RR | 16.49/16.47/16.44/16.44 | 12.30/12.22/12.00/12.04 | **16.67/16.67/16.67/16.67** |
| A108 right event/final | 49.99%/49.99% | 49.96%/49.96% | **50.00%/50.00%** |
| A108 prog F/R | .313/.216 | .226/.155 | **.304/.219** |
| A108 diag / flips | .284 / 32.0 | .206 / 23.4 | **.284 / 32.3** |
| A108 same-axle | .091 | .080 | **.086** |
| A108 maxlift FL/RL/RR | .377/.105/.138 | .222/.110/.140 | **.353/.108/.118** |
| A108 lift_excess (FL) | 426.3 | 205.2 | **348.1（296.9）** |
| A108 EMA load diff | .254 | .294 | **.250** |
| UP reached_top / fall | 109/192 / 78 | 110/192 / 54 | **119/192 / 54** |
| UP new FL/FR/RL/RR | 6.8/6.8/6.3/6.4 | 6.4/6.3/5.9/6.1 | **7.26/7.17/6.76/6.88** |
| UP right event/final | 50.18%/50.18% | 50.04%/50.04% | **50.06%/50.06%** |
| UP prog F/R | .152/.114 | .132/.095 | **.148/.103** |
| UP diag / flips | .113 / 12.2 | .101 / 11.2 | **.111 / 12.9** |
| UP same-axle | .074 | .069 | **.071** |
| UP maxlift FL/RL/RR | .716/.368/.368 | .700/.848/.728 | **.722/.568/.407** |
| UP lift_excess (FL) | 540.5 | 487.0 | **483.3（372.0）** |
| UP EMA load diff | .117 | .123 | **.112** |
- **Q2 目标判定（vs 6000；核心=右腿事件占比↑、进度差↓、对角占比/切换↑、同轴↓、抬高超限(per-trial)↓、负载差↓；A108 与 up 均需满足）**：`q2_summary` verdict **w3N_7000: met=False**，**classification=`partial_diag_right_improved_penalties_not_all_down`**（diag/right 已升，但 progress/same-axle/lift 未全降 → **部分改善、未达目标**；非 penalty-only）。
  - **绝对 vs 每 trial/每 tick（避免步数放大；gait 建议）**：A108 ticks/trial 4000 511.95 / 6000 815.71 / 7000 517.29；lift_excess/trial 3.947 / 1.900 / 3.223（FL 3.374/1.460/2.749）；lift_excess/tick .00771/.00233/.00623；up ticks/trial 511.18/540.92/551.68；lift_excess/trial 2.815/2.536/2.517（FL 2.087/1.869/1.937）；/tick .00551/.00469/.00456。→ 7000 vs 6000：A108 因 6000 大量超时（815 ticks/trial）绝对/每trial 不可直接比，per-tick 7000 .00623 > 6000 .00233 但 < 4000 .00771；UP per-trial 2.517<2.536、per-tick .00456<.00469（改善），FL/trial 1.937>1.869（略升）。
  - **达成/改善**：右腿事件占比 A108 49.96→50.00% / up 50.04→50.06%（微升，仍≈50%）；diag A108 .206→.284 / up .101→.111；flips 23.4→32.3 / 11.2→12.9；后肢高抬 up RL/RR .848/.728→**.568/.407**、A108 RL/RR .110/.140→.108/.118；EMA 负载差 .294→.250 / .123→.112；new treads 12.2→16.67 / 6.4→7.26；UP lift_excess 487→483（其中 FL 372）；UP top 110→119。
  - **未达**：progress diff 未降（A108 front/rear .226/.155→.304/.219；up .132/.095→.148/.103 —— 总进度大增导致绝对差回升；需结合进度归一化解读）；**same-axle 未降**（A108 .080→.086；up .069→.071）；**A108 lift_excess 未降/FL maxlift 未降**（205→348、.222→.353；因 A108 从 73 恢复到 108 全过、步数/抬腿增加）；**右腿事件占比仅 +0.04pp、未显著上升**；**末级 50% 不单独判 OK**。
  - **判读**：7000 的 Q2 是“**部分改善但未达目标**”——对角/切换/后肢高抬/负载/步数/低速恢复显著；但右腿占比未显著提高、same-axle 未降、progress/FL lift 指标受总步数恢复影响未达核心条件；**如实标 Q2 未达目标**；7500/8000 看是否进一步改善（右腿事件占比>基线、same-axle 降、FL lift/进度差在同等进度下改善）。
- 说明：Q2 指标为独立 eval-harness 实现（非奖励/门）；gait-audit 独立实现 `q2_gait_metrics_<tag>.json` 抽样复核；4000/6000/7000 同口径。

## 6 对照与判定
| 指标 | **7000 (r07)** | 6000 (r06) | 4500 (r06) | 4000 (NC ref) | r05 2000 (±12 legacy 仅参考) |
|---|---|---|---|---|---|
| oldgate failed | **strict,gait**（strict6/gait6/stairs12） | strict,gait,stairs（strict5/gait4/stairs0） | strict,gait,stairs（strict4/gait9/stairs11） | strict,gait,long（strict7/gait11/stairs12） | strict,gait（strict8/gait10/stairs12） |
| A108 | **108/108** | 73（timeout35） | 105 | 105 | 105 |
| B108 | **108/108** | 72 | 97 | 99 | 103 |
| flat210 | **177**（rotL4、mixedR6） | 184 | 176 | 179 | 179 |
| slope | **171/2/47** | 167/4/45 | 164/4/44 | 165/2/44 | 167/0/41 |
| 四腿 | **0/10** | 1/10 | 2/10 | 0/10 | 1/10 |
| probe 480 (weighted) | **155 / .2084** | 149 / .2017 | 163 / .2200 | 179 / .2392 | 172 / .2350 |
| up / top | **.2718 / 119** | .2733 / 110 | .310 / 117 | .395 / 110 | .328 / 121 |
| down / bottom | .80 / 18 | .7289 / 9 | .80 / 11 | .80 / 18 | .80 / 19 |
| rough cleared / falls | 42 / **1** | 32 / 0 | 34 / 0 | 41 / 0 | 41 / 0 |
| current warm / lane_min / flat / full_flat | .97641 / **.62327** / **.67951** / **.46683** | .98170 / .53617 / .75595 / .39352 | .98086 / .50473 / .68206 / .3530 | (initial .98253/.35796/.71453) | .98363 / .72202 / .8075 |
| Q2 verdict (vs 6000) | **未达目标**（部分改善） | — | — | — | — |
- **r07 目标**：A108≥95 ✓、B≥90 ✓、stairs≥12 ✓、probe≤.235 ✓、no HOLD ✓；**gait 6≥11 ✗、strict 6≥7 ✗、flat 177≥179 ✗、current lane_min .623≥.70 ✗** → **未达目标、不作候选**。
- **结论**：**7000 无 HOLD**（60 完整、flat0、无 2×、two_bad 因 A108 108 重置）、低速专项恢复非常明显（A108/B 108/108、stairs 12、cone 171、slope 171/47、probe up top 119、full_flat .4668、A108 diag/flips 回 4000、up 后肢高抬/load 改善）；但 **strict/gait 仍低、knee_x 回退、flat 177<178、四腿 0/10、rough 1 fall、current rough/flat<.70、Q2 核心未达** → **不作候选；4000 部署包不变、r06 4500/6000 不替代 4000**；继续训练看 7500/8000（训练继续；7500 ~20:30–20:50、8000 ~21:55–22:25）。final 仍 `w3a_10000`；不筛 seed/不放宽/不晋级。

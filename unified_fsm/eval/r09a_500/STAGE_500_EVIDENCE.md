# W3.2-r09 Stage A — w3Q_500 official eval evidence (2026-12-26 03:19:51)

**Scope**: r09 Stage A (arm `w3Q`; launch 02:01:34; contract `b1ffe9b0…`, freeze `8684ee7c…` 21, plan `99dbf01a…`, amendment 1 `0990226510f6ea476425bab9a0f5765be2c6154ef8436441eb7f3824407ef3da`). **Only `w3Q_500` evaluated** (no `w3Q_250` eval; no 500/750/1000 r08 eval; 250 saved weights only); eval 03:06:09–03:19:51 (wall 821.16s); `runs/w3Q_500` SHA256SUMS OK; `run_manifest.json` `d0130f52…`; 500 model `50e0c227…`/ONNX `ae525a6f…`/config `616727bb…`; 500 naturally completed `PPO_DONE rc=0` 03:05:07. **r08/r07/r06/r05/4000 read-only; 4000 `aa132ac1…` unchanged; final remains W3.4 `w3a_10000`.**

## 0 结论（先看）
- **HOLD = []（无 HOLD）**；`flags=[]`；last_good = **`w3Q_500`**（latest non-HOLD）；`rollback.triggered_at=null`（无 HOLD 触发；不自动回滚）；60 组完整（60/60、240/240、120/120、缺 0）；flat probe 0/48 fall；无 2×；two_bad prior 7500 好（A108 108）+ 500 A108 108 好；nonfinite 无；initial critic 7500 waiver A（record-only）。
- **Stage A 目标（contract.targets.A + amendment 1）：NOT met**（hard 7 项未过 + stretch rev 未过）。
  - **硬项通过（9）**：A108 **108/108**（≥95）；**n10 v=.32 12/12（≥10/12；硬门 PASS）**；n20 .32 24/24；timeout/stall 0；B **108/108**；oldgate stairs **12**；flat **179**（≥179；0 fall）；down_06 probe **0** falls；down-special **h=.06 100%**（12/12）；slope fwd **173**（≥160）；iso **47**（≥36）。
  - **硬项未过（7）**：oldgate gait **7<11**；oldgate strict **6<7**；current EV lane_min **0.34395<0.70**（rough_stones .344；rough_bumps .706；down_06 .717；flat .771）；four_leg **1/10<2**（仅 rear gapR 1.95≤2.15 过）；down_08 probe falls **24/24**（要求 ≤12）；down-special **h=.08 0%**（要求 ≥50%；.12/.16 0%）；down_fwd **0/6**（要求 ≥3）。
  - **Stretch**：rev **2/192=1.04%**（要求 ≥10%，stretch 20%；prior 5/192=2.6%）。
  - **Record**：downhill 官方 10/15 **28/32=87.5%**（10° 16/16、15° 12/16；与 prior 7500 相同；20/25 record 0/32）→ **Stage A 仅记录；无改善**；down-special T800 12/48=25%（= prior；h.06 100%/h.08/.12/.16 0%）；Q3/Q4 诊断仅记录（无 verdict；Q4 up-only 不在本轮）。
- **Stage B 门禁：NOT passed**（Lead 门禁：无 HOLD 且 A108≥95 且 n10 .32≥10/12 且 down_08≥50% 等）——down_08 probe **24/24=0% pass**（要求 ≤12 falls / ≥50% pass）与 down-special h=.08 **0%<50%** 未过，且 Stage A 硬项 7 项未过。→ **不自动进入 Stage B；不启动任何新 eval/训练；r09A 不晋级/非候选；待 Lead/用户决定（停 r09 或定向 Stage B/调整）**；500 现场保留；4000 不变。
- **与 r08/r07 对比（信息）**：A108 108（r08 250 108；r08 750 77、1000 72；A108 ≥95 达成且 .32 无停滞）；B 108（r08 250 107）；flat 179（250 171；目标 179 达成）；flat 0/48 fall（r08 250 1/24 HOLD → 本轮无 HOLD）；down_06 0；probe weighted **.2038**（250 .2047；r07 7500 .2146；2× .5142）；但 gait 7（250 6）、strict 6（250 4）仍低于 7/11；current lane_min .344；four_leg 1/10；down_fwd 0/6；down_08 仍 24/24；rev 1.0%；down-special 与 prior 相同；downhill 与 prior 相同。→ **r09A 修掉了 r08 的 flat HOLD/低速停滞/A108 回归，但 down/rev/current/four-leg/gait/strict 未达 Stage A 目标；Stage B 门禁未过。**

## 1 A108（full 108；单列 v=.32 + timeout/stall；硬门 n10 .32≥10/12）
| n | v=.32 | .45 | .60 | 合计 | fall/side/timeout/stall |
|---|---|---|---|---|---|
| 10 | **12/12** | 12/12 | 12/12 | 36/36 | 0/0/0/0 |
| 20 | **24/24** | 24/24 | 24/24 | 72/72 | 0/0/0/0 |
| all | **36/36** | 36/36 | 36/36 | **108/108** | 0/0/0/0 |
- `stall = timeout 且 x_end < 1.30`：**0**；n10 .32≥10/12 **PASS**；A108≥95 **PASS**；gait 独立回放 36/36 一致（.32 n10 12/12、n20 24/24）。

## 2 旧门 / 地板 / 专项
- **oldgate**：strict **6**、gait **7**、lab 24、long 24、wide 12、stones 11、zero 12、cone 173、stairs **12**、rc4 4、rc_climb 6、stairs_fwd 0、down_fwd **0**；failed **[strict, gait]**（正式门 floor fail = warnings，非 HOLD）；stairs 12≥12；down_fwd 0/6<3（target fail）。
- **B**：**108/108**（ball 108；fall 0/side 0；npair 0/off 0/mesh 0）；≥90 PASS。
- **flat 210**：**179/210**（fall 0；rotR 16；fwd 18/rev 18/strafe 20/rotate 21/mixed 30/zero 6/push 18/fwd80 0/mixedR 6/swp40 6/swp80 0/rotL 5）；≥179 PASS。
- **slope 480**：fwd **173**（≥160 PASS）、rev **2**（/192=1.04%<10% stretch fail）、iso **47**（≥36 PASS）；full 30/120 fall .25。
- **probe flat48（504）**：flat **0/48**（无 HOLD）；up 47/192（.245；top 132/192=68.8%）；down 72/96（.75；down_06 **0/24**、down_08 **24/24**、down_12 **24/24**、down_16 **24/24**）；slope 30/120（.25）；rough 1/48（.021；baseline 0 → warning rough_above_baseline；< .2084 不 HOLD）；weighted **.2038**（baseline .2571；2× .5142 → 无 2×）；down_08 probe falls 24>12（target fail）。
- **four-leg / 60-group**：60/60 valid（front 60/rear 60）、240/240、120/120、缺 0 → **complete**；**four_leg 1/10**（pass 仅 rear gapR 1.95≤2.15；fail 9：FL_H 27.73>25、RL_H 4.13<6、front gapH 12.28>11.4、rear gapH 12.10>10.2、front gapR 4.89>4.45、front D 9.02>8.4、rear D 9.51>7.95、FR peakX −2.79<−1.5、FR R 3.17<3.5）→ target ≥2 fail。
- **current-weight EV（500；w3_critic_eval_r09 on model_500）**：warm **.97499**、flat **.77147**、full **.93519**、full_flat **.45935**；lane_min **.34395（rough_stones）**；低 lane：rough_stones .344、rough_bumps .706、down_06 .717、flat .771、up_12 .888；lane_min<.70 warning；按 20-lane 正向 gate 仍未过（记录；非 HOLD）。
- **initial critic**：7500（W32 EV 重算/等价）warm .97716、lane_min .42376（rough_stones）、flat .56615、full .94342；gate false → **waiver A（r09/w3Q；record-only；`WARM_GATE_RULING.json` `8062fe76…`）**。
- **two_bad**：prior 7500 A108 108 good；500 A108 108 good；无 two_bad；evaluated_order `[7500(prior), w3Q_500]`。

## 3 专项（修正协议）
- **down-special T=800（48）**：**12/48=25%**（= prior 7500 12/48；T=510 时 6/48）；by_height：**h=.06 12/12=100%**（h.06 keep 100% PASS）、**h=.08 0/12=0%**、h=.12 0%、h=.16 0%；by_cmd：.20 25%（6/24：仅 down_06）、.30 25%（6/24：仅 down_06）；目标 h=.08≥50% **FAIL**；.12/.16 记录 0%。→ Stage A 未改善 down_08+；与 expert-replay “h=.08 后双轮悬空/gap/pitch”一致。
- **downhill（官方 10/15 = 32；record 20/25 = 32）**：official **28/32=87.5%**（10° **16/16**、15° **12/16**；4 fall 15°）；record 20/25 **0/32**（20° 0%、25° 0%）；与 prior 7500 完全相同（prior 28/32）；Stage A record-only；**Stage B 目标（15°≥15/16、10° 16/16、overall≥30/32）未达**（15° 12/16、overall 28/32）；20/25 仅记录/stretch。
- **Q2（修正；vs prior 7500；A108 108 + UP 192）**：verdict **False**；classification **`not_met_penalty_only_no_diag_right_improvement`**。A108 缺：right_event/final（50.00%）、progress_front、diag_flips、same_axle、**lift_posterior**、load_diff（progress_rear↓、diag_frac↑、lift_excess/FL↓）；UP 缺：right_event/final（50.1% vs 50.1% 未升）、progress_front、**lift_posterior**（RL 未降；UP diag_frac/flips↑、same↓、lift_excess/FL↓、load↓、new↑、progress_rear↓、top 132）。
- **Q3（Stage A 无 verdict；修正诊断，W3 wide front 18；Q3 off）**：500 pass **5/18**（7500 6）；extra **39.06**（7500 39.33，−0.7%）；excess6 **1.706**（1.550，+10.1%）；height_max .176（.162）；impact **.611**（.572，+6.8%）；p95 **2.712**（2.492，+8.8%）；roll **1.333**（1.213，+9.9%）；accel **4.444**（3.890，+14.2%）；W1 见 `q3/w3Q_500_q3_metrics.json`。→ 仅诊断，无 HOLD/verdict。
- **Q4（Stage A 无 verdict；修正诊断；active n/excluded；Q4 off；up-only 不在本轮）**：A108 108 pass（active 108/no-active 0）：diag .4138（7500 .416）、same .0861（.0848）、TD .7375（.7474）、accel 6.0805（6.0835）；W3 wide 5 pass/5 timeout（active **18/0**）：diag **.1962**（.1607，+22.1%）、same **.1269**（.1383，−8.2%）、TD **.5182**（.4861）、accel 4.444（4.050）；down 6 pass/14 timeout（active **44/4**）：diag .0126（.0110）、same **.3430**（.3218，+6.6%）、TD .2244（.2439）；flat active 12/0：diag 0、TD .0487（.0464）、accel .5281（.5361）；→ 仅诊断，无 verdict；Q4 up-only 为 Stage B 计划（未执行）。
- **四个诊断对比**：`q2_metrics_r09.json` `3c53abca…`；`q3_metrics_r09.json` `73c49278…`；`q4_metrics_r09.json` `36173187…`；`down_special_metrics_r09.json` `312f4046…`；`downhill_metrics_r09.json` `7c33d6ee…`。

## 4 过程/完整性/证据
- Eval：oldgate 168.4s、probe 75.3s、stairs 35.5s、flat 39.7s、slope 141.4s、B 43.4s、rich 3.9s、current EV 109.3s、Q2 115.2s、down-special 13.7s、downhill 6.4s、Q3 12.7s、Q4 55.5s、summaries；wall 821.16s；`run_manifest.json` `d0130f52…`；`runs/w3Q_500/SHA256SUMS.txt` OK；`precheck --models w3Q_500` **PASS**（`logs/precheck_w3.json` `70b67ba2…`；model manifest/onnx/oldgate 检查通过）。
- 关键文件 SHA：`reports/oldgate/w3Q_500.json` `a0a73285…`/meta `b8923038…`；`current_critic_ev_500.json` `f98d06b9…`；`q2/w3Q_500_q2_metrics.json` `4aacbbd0…`；`down_special/w3Q_500.json` `8c05add8…`；`downhill/w3Q_500.json` `2c46407b…`；`q3/w3Q_500_q3_metrics.json` `fa86718a…`；`q4/w3Q_500_q4_metrics.json` `4e43650b…`；`w3_summary.json` `68b3685b…`；`w3_trends.md` `3277cf0c…`；`reports/FILES.sha256`（最终见收尾消息）。
- **保留 500 现场（`runs/w3Q_500`、`reports_oldgate/w3Q_500.*`、`reports/{q2,q3,q4,down_special,downhill}/w3Q_500*`、`reports/current_critic_ev_500.json`）；不删除/不覆盖；不启动 Stage B/任何新 eval；不自动停/晋级/放宽。**
- **状态**：r09A 500 = **无 HOLD、Stage A 目标未达、Stage B 门禁未过**；r09A 非候选/不晋级（待 Lead/用户定：停 r09 或定向 Stage B/调整）；`last_good=w3Q_500`（latest non-HOLD；研究记录）；rollback 无触发；4000 不变；r08/r07 只读；final W3.4 `w3a_10000`。

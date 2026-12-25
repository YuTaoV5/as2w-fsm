# 部署交付包：`w3L_4000`（W3.2-long r05 4000 轮；±12 轮合同；SIM_ONLY）

> 交付日期 2026-12-25（下午）；用户要求：**训练一路跑到 6000，并给 4000 的部署交付包**。本包为 4000 权重的部署候选交付；**非最终验收、不自动晋级**；final 仍 W3.4 `w3a_10000`。**SIM_ONLY；未做真机/DDS/LowCmd/发布/部署验证**；真机部署须另行台架/安全评审与签核。详见 `DEPLOYMENT.md`。

## 1. 为什么选 4000（部署选择）
- r05 长跑中 **4000** 是“去掉轮 12 rad/s 钳制”之前的**最新完整点**，仍按 **±12 rad/s 轮合同**训练/评估；与机器人/F160 参考合同一致，适合作为**部署候选**。
- 同批后续点：4500（r06 无钳制）测试不优于 4000（旧门 strict4 vs 7、flat176 vs 179、B97 vs 99；亮点仅 probe/四足）；r06 继续向 6000 为研究延续。r05 其他点：**2000** 最均衡（flat179/A108 105/B103/slope167/current 全≥.70；已出 2000 交付包）、**3500** A108/B 最强（107/106，gait8）、**3750** 次（106/105/gait11）；**3250 HOLD**（真实缺 1 action，不作候选）；3000 次之；250/500/1000 过程点。
- 4000 特点：flat **179**（0 fall）、A108 **105**（fall0）、slope **165/2/44**、gait **11**（continue 过）、**stairs 12**、zero 12、cone 165、long 23；**current EV warm .98253**（full .95976/full_flat .33153）；旧门 formal 未过（strict 7<9、gait 11<12、long 23<24），continue strict 7<8。**详见评估**。

## 2. 身份与哈希
| 项 | 值 |
|---|---|
| tag / 来源 | `w3L_4000`（r05 长跑；arm `w3L`；checkpoint 4000/6000） |
| model.pt | `weights/model_4000.pt` — SHA **`d74ef95585648dec0ff3b820f23365f421c052aca0ad1f380342ddfed0df582c`**（2,311,953 B；30 tensors） |
| policy.onnx | `weights/policy.onnx` — SHA **`fa9a9491d35f3f309edf9784f542fa6dd35d2f9d42031657838e668311453b0c`**（1,067,035 B；parity 5.25e-6） |
| config | `weights/config_4000.json`（4096×21×6000 目标；init/anchor `w3a_200` dc8ef824；critic `w3b_critic` ff7a3cd6；seed619；actor 1e-6/critic 1e-4/soup100/std .01；W32；base+down；无 Hf 等；no_guard） |
| 合同/冻结 | `weights/training_contract_r05.json`（`50c89952…`）、`weights/freeze_r05.sha`（`7b842608…`）；world `9de0bc4d…`；轮 ±12（r05 合同） |
| 训练曲线 | `weights/train_log.json`（it 1..4000；EV/ret/fall/flat rmse 等） |
| 回退 | `fallback_w3a_200/`（W3.1 last-good；±12 同合同；见其 README） |

## 3. 评估结果（主评估 = r05 ±12 部署合同口径；`eval_primary_r05_pm12/`）
- **HOLD：无**（60 组 **60/60、240 动作、120 对、缺 0/0**；flat **0 fall**；无 macro 2×；two_bad=false；checkpoint-only；`endpoint_qualified=true`）。
- **旧门**：strict **7** / gait **11** / lab 24 / long **23** / wide 12 / stones 12 / zero **12** / cone **165** / stairs **12** / rc4 4 / rc_climb 6；**failed strict,gait,long**；continue **strict 7<8**（gait 11 过）。
- **旧评测**：flat **179/210**（0 fall；rotL 5/6、rotR 18、swp40 6/6、mixedR 0、fwd80 0/6）；A108 **105**（10 36/36、20 69/72；fall 0、side 3、**outside 16**）；B108 **99**（fall 2/side 7）；坡面 **165/2/44**；60 组完整。
- **四腿（W2.6 目标）**：**0/10** 通过（FL 27.56、RL 4.18、gapH 12.54/12.26、gapR 4.95/2.47、D 9.40/9.65、FR peakX −2.95、FR R 3.08；Hf 48/60、Hr 60/60）。
- **480 局探针**：**180/480（37.5%）、weighted .2405**；flat 0/24、up 79/192（.4000）、down 72/96（.80）、slope 29/120（.2418）、rough 0/48；无 2×、无平跌。
- **Critic EV**：初始（w3b，**非当前权重**）warm .97790 / lane_min .81017 / full .93167 / full_flat .17938；**当前 PPO 权重**：warm **.98253** / lane_min **.35796（rough_stones）** / flat .71395 / full **.95976** / full_flat .33153（weakest rough_stones .358、flat .714、rough_bumps .913、slope_05 .941）。
- **warnings（非 HOLD）**：formal strict/gait/long；continue strict 7<8；四腿 10 项；current lane_min .358（rough_stones）；无 flat/A/B/rough warning。
- 对照：vs 2000（A105=105、B99<103、flat179=、slope165<167、gait11>10、strict7<8、long23<24、outside16>0、probe .2405>.2350、current .358<.722）；vs 3500（A105<107、B99<106、flat179=、slope165>160、gait11>8、probe .2405>.2254、current .358>.271）；vs w3a_200（A+17、flat+4、B+7、gait11<12、stairs12=12）；**2000 仍最均衡，3500 A/B 最强，4000 为部署候选（±12 合同 + 最新完整 + 均衡/current 较 3500/3750 稳）**。
- 证据：`eval_primary_r05_pm12/STAGE_4000_EVIDENCE.md`、`oldgate/`、`reports/`、`probe/`、`current_critic_ev_4000.json`、`w3_summary.json`、`w3_trends.md`、`guards/guard_4000.json`、`guards/harvest_4000.json`。

## 4. 无钳制新环境参考（`eval_ref_noclamp/`；仅参考）
- r06 去钳制环境重测 `w3L_4000`：A108 **105**、flat **179**、B **99**、slope **165/2/44**、probe **179/480、.2392**、oldgate strict7/gait11/lab24/long23/wide12/stones12/zero12/cone165/stairs12/rc4 4/rc_climb6、outside 16；初始 critic on no-clamp：warm .98253/lane_min .35796/flat .71453/full .95874（**warm gate false 仅 rough_stones；continuation waiver A 已记录**）；新 no-clamp baseline/2× 见 `baseline/`。**与 r05 ±12 主评估不可混用**；若部署平台轮限幅不是 ±12，请按此参考并重新评估。

## 5. 怎么用（3 步）
1. 解压/校验：`sha256sum -c SHA256SUMS.txt`；核对权重/ONNX SHA（见上表）。
2. 读 `DEPLOYMENT.md`：按接口（obs 342/action 16/50 Hz/轮 ±12/力矩 ±15）与检查清单做台架/预部署仿真；参考 `OBS_ACTION_SPEC.md`、`deploy_assets/verify_onnx.py`、`DEPLOY_VERIFY.json`。
3. 记录并对照 `eval_primary_r05_pm12/`；异常回退 `fallback_w3a_200/`；真机部署前走安全/项目签核。

## 6. 限制与风险（必须随包阅读）
- **非最终验收**：旧门 formal 未过（strict/gait/long）；continue strict 7<8；四腿 0/10；`flat fwd0.80` 0/6；`down_08/12/16` 24/24 摔；`up_20/t45/long` 仍高；rough_stones current EV .358；A108 side3/outside16（20 级低速接近偏慢，非侧向越界）；B 99（fall2/side7）。
- **训练/评估前提**：4000 按 **±12 rad/s 轮钳制**训练；去钳制（r06）是研究延续（4500 不优于 4000；继续至 6000）；不要假定无钳制平台与 ±12 平台等价。
- **延迟/仿真差距**：真实链路 40–80 ms 未覆盖（d12：注入 40 ms 时零指令倾斜 p95 2.59°→31.62°）；sim2sim MJCF 差异（d11/d13）；contract deviations d1–d15 详见 `weights/export.json` 与 `DEPLOYMENT.md`。
- **SIM_ONLY / 未真机验证**：不含 DDS/LowCmd/publisher/部署脚本；不得直接宣称真机可用；不碰真机/旧 run/w2_6/W1。
- **历史**：3250 HOLD 排除；2000/3500 交付包为 ±12 legacy；r06 4750/5000/... 训练中不评；final 仍 W3.4 `w3a_10000`；不筛 seed/不放宽/不自动晋级。

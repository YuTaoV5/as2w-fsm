# P3 楼梯专家 · 部署候选交付包（2026-12-17，候选版，未上真机）

> **一句话**：按修正后的评估器（单次 EMA = 训练/部署一致；"遇立面再抬"口径 (a)）对当前全部楼梯权重做了统一复评；**主推 `P3-U11a-m40`，备选 `P3-U10a-m120`**；本包给出 ONNX/配置/接口/参考实现/补丁/验收/回滚/真机测试卡。
> **重要限制**：**尚无任何权重通过全部验收门**（遇立面空抬/早抬/clean/左后轮 clear/full_clear 未达标；覆盖 88% 未到 90%；下行/统一未成；S7/S8/S6 0）；**本包定位为"当前最强最鲁棒 + 明确未达项"的低速短段真机试验候选**，不是全功能放行；**ARM64 构建/真机验证尚未完成**（缺部署机/构建树，见 §5）。

## 1. 选型结论（依据 `docs/DEPLOY_EVAL_REPORT.md`、`acceptance/DEPLOY_EVAL_MATRIX.md`）
| 角色 | 权重 | ONNX SHA256 | 关键能力 | 主要未达/风险 |
|---|---|---|---|---|
| **主推 primary** | **U11a m40**（warm U6a m60；486 obs；见 `training/`） | `bcf51c128bc07c39fa6a240225cb16dec73c022b8c4315ef16938481abdcd755` | 随机 20 抽 **19/20（1 摔）**；侧倾 **13.6/21.8°**；覆盖 **51/60（85%）**；常规 **S1 46/48**、canonical 16/16、real 12/16、S12 15/16、replay ✓；fold 168.9°、kneeLead 0%；空抬/早抬 43/48%、clean 22%、左后 clear 0.9cm | 空抬/早抬/clean/左后 clear/full_clear 未达 (a) 门；覆盖 85%；S7/S8/S6 0；下行 0；未做 30min/多 seed（进行中） |
| **备选 fallback** | **U10a m120**（warm U6a m60；486 obs） | `5a73c41d0ca78ffb8be5b8e14c5c3a38fcbe1fbe5ec2b6b97c2c7a43bdb97903` | 随机 19/20；侧倾 13.2/**17.2°**；覆盖 **53/60（88%，最佳）**；S1 46/48、canonical 15/16；空抬/早抬 41/46% | **real det 0/8（7/16）**、S12 11/16、replay ✗、near .583；折腿/关节以 C 最终表为准 |
| 回滚 | v449（五阶段链现基线） | `1bda23a21beb179b3a28e1770e628b147499a34728cf5be2cecead9548f9f8de` | 原 v449 L28/D6（见 `rollback/`） | 旧模型：后轮拖滚/左后不抬/长踏面 OOD（1217 实测） |

**为什么不是别的候选**：U10a m60 随机 20/20 但后 fold 178–180° 折腿 hack；U11b m40 canonical 48/48 但随机 14/20、kneeLead 7.1%；U11a m60/m80/m100+ 覆盖/侧倾/随机回落（m100 16/20）；U8 m60 随机 15/20；U7d m60 随机 17/20、侧倾 53.7°；U6a m60 旧设计、S7 2/16、无 proprio；U9/U9b 不稳；A3c 12/20、覆盖 31/60。详见 `docs/DEPLOY_EVAL_REPORT.md`。

## 2. 包内容
```
model/primary/   policy.onnx + export.json + deploy.yaml + ckpt_model_40.pt
model/fallback/  policy.onnx + export.json + deploy.yaml + ckpt_model_120.pt
docs/            DEPLOY_EVAL_REPORT.md（选型/能力/未达/风险）、REAL_ROBOT_INTERFACE_SPEC（接口/保护表）、
                 PROPRIO_OBS_SPEC（U8 24 维本体感觉）、REAL_ROBOT_ACCEPTANCE、REAL_ROBOT_TEST_CARD（真机首轮测试卡）、
                 ENCOUNTER_LIFT_GATE（(a) 口径）、COVERAGE_GATE、SINGLE_EMA_CORRECTION（双 EMA 修正）、
                 REAL_ROBOT_1217_DIAG、FINAL_TABLE、ROBOGAUGE_ADAPTER_SPEC、docs/09、docs/10
deploy_patch/    ref_p3_policy.py（numpy 黄金参考：obs/解码/保护/DDS 映射/U8 特征）、deploy_yaml_template.json、
                 p3_stair_controller.{hpp,cpp} + patch_tree_p3.py（strategy 5 纯 P3 策略补丁，见 §5）、README、bench
validation/      primary/ fallback/：random 20、encounter、event、cover、unified（含 ff_det/ff_jit/replay）、
                 30min/多 seed（如已出）JSON；汇总见 docs/DEPLOY_EVAL_REPORT.md
training/        train_config（U11a/U10a）+ 权重来源；seed/奖励/几何
rollback/        v449_deploy.yaml + flags + README + ROLLBACK.md（回退步骤/触发条件）
figures/         fig10_deploy_candidates.png（候选能力对比）
MANIFEST.json / SHA256SUMS.txt
```

## 3. 接口与安全边界（必须遵守）
- **ONNX 输出=最终动作**（腿 EMA α=0.6、轮速 cap 0.50、clip ±100 **已烘在图内**）；**控制器不得再 EMA/轮速 cap**；只做 **Option A 相位软限位→PD**、保护/安全停。
- **obs 486** = 6 帧 × 81（57 基础 + 24 本体感觉：slip/blocked_dur/tau_wheel/lift_fk/t_since_lift/t_since_blocked；每轮 6 维；**不含台阶几何**）；6 帧最新在前；`last_action`=Option A 后最终动作；U8 `wheel_req`=10×ONNX 轮输出（cap 后）。
- **动作**：腿 `q_target = q_default + 0.25·a`（kp 55/kd 2）；轮 `vel_target=10·a` rad/s（cap ±5.814 rad/s，kp 0/kd 2）；EFFORT hip/thigh 60、calf 90、foot 15 Nm；damping 全 2。
- **（a）口径**：踏面/远离立面不抬；遇立面（触/受阻）→立刻抬；允许先触立面；不拖不滚、越沿 clear≥4–5cm、每腿各自抬；禁止任何规则抬腿/FSM/相位/后处理改写；训练/评测已按此。
- **保护表**：见 `deploy.yaml` protection 与 `docs/REAL_ROBOT_INTERFACE_SPEC.md §6`；只做限幅/降速/阻尼/停/退出；腿速 WARN 10/HARD 18（避免正常步态误停；需用固件表/1217 回放标定）、轮速 10/15、腿力矩 0.5/0.7×EFFORT（实测 tau 优先）、轮力矩 PD 10/14 或实测 6/9、roll 12/25、pitch 25/40、卡滞/空转/L1/看门狗、到顶/卡住自适应安全停；**不参与抬腿决策**。
- **LowState**：DDS 序 [FR,FL,RR,RL | 轮 FR,FL,RR,RL] → 策略 leg-major；轮 q 置 0；dq 实测；tau/temp 可用（无逐电机电流；整机 motor_a 仅后备）。映射见 `docs/REAL_ROBOT_INTERFACE_SPEC.md §2.1`，用 1217 `low_capture_fast.log` 回放校验。

## 4. 已知未达项（交付即如实告知）
1. **遇立面口径 (a)**：空抬/早抬 43/48%（目标 ≤15%）；clean_pair 22%（目标 ≥80%）；左后轮越沿 clear 0.9cm（目标 ≥4）；full_clear 49%（≥0.8）；贴面≤3 帧 63%；drag 103 / 滚上 71 帧（目标≈0）；enc_pass 0%。
2. **覆盖**：51/60（85%）；n=10 11/15、tread 0.45 11/11、窄 1.6 14/19；目标 ≥90%。
3. **常规**：S1 46/48、canonical 16/16、real 12/16、S12 15/16、replay ✓；**S7 直行 0–2/16、S8 停车再启动 0/12、S6 转向 0/16**。
4. **下行/统一**：上行专家下行 0/20（D5 0/48）；A2c 单专家 cover_down 13/20（n10 0/4、ydrift 2.0m）；**统一未成**。
5. **安全/关节**：fold 168.9°（≤165 目标，略超）；kneeLead 0%；near-face .633（≥0.8 目标）；前 thigh/后 thigh 以 C 最终表为准；多 seed/30min 待补（进行中）。
6. **工程**：ARM64 构建/真机零验证；保护表初值待固件表/1217 回放标定；U11a/U10a 训练未加入腿速软罚（腿速峰值可能触 WARN/HARD，已放宽 HARD 18 并建议首轮低速）。
7. **未覆盖场景**：逐级缺口/非均匀宽度/破损缺角/带坡组合；下行/长距离/转向/倒车。

## 5. 构建与部署（待部署机）
- 本机**无五阶段 C++ 构建树/ARM64 工具链**：已从 SMB 取得 1215v1 五阶段源码 `/home/robot/as2w-stair5-src-1215/` 并据此准备补丁（`deploy_patch/`）；真机 1216v3/1217 构建树在部署机 `D:\AS2W运控\AS2-W_CPRO_V3_Simple`，**需部署同事把树/构建环境给到，或由部署同事应用补丁并 `cpro_build.sh` 构建**。
- 步骤：① 应用 `deploy_patch/patch_tree_p3.py`（或手工按 `deploy_patch/README`）→ 新 `p3_stair_controller` + `as2w_publish.cpp` strategy 5 改造 + 保护表 + 到顶/卡住/L1；② 放入 `model/primary/policy.onnx` + `deploy.yaml`（SHA 校验）；③ `cpro_build.sh` → CTest → 离线 audit；④ 台架/轮架空转 bench（ref↔controller 逐帧 ≤1e-5；保护单测；L1/到顶/卡住演练）；⑤ 真机按 `docs/REAL_ROBOT_TEST_CARD.md` 低速短段；⑥ 异常按 `rollback/ROLLBACK.md` 切回 v449。

## 6. 待用户/部署方提供
1. **1216v3/1217 五阶段构建树或部署机访问**（或指定编译负责人）；2. 固件**楼梯类保护表原始阈值**（用于替换初值）；3. 真机测试时间/安全边界；4. 是否需要覆盖逐级缺口/非均匀宽度/破损边/带坡组合。

---

## 7. 评估器最终评分与选型（C `DEPLOY_EVAL_MATRIX.md`，单 EMA，(a) 口径）
C 的加权评分（100 分制；硬门单独列）：**U10a m60 55.5（但后 fold 178.2° 折腿 hack、S1 43/48、canon 0|7、硬门 3/8 → 不作主推）**；**U11a m40 53.5（硬门 6/8，PRIMARY）**；**U6a m60 51.0（硬门 5/8，ALTERNATE）**；**U10a m120 46.3（硬门 4/8，FALLBACK-over-cover/roll）**；U11a m60 45.3；U10a m100 40.4；U10a m80 38.4；U8 m60 36.6；U11a m80 36.2；A3c m75 34.9；U9b m40 33.6；U11b m40 32.5；U7d m60 22.5；U8 m100 6.7；U11a m100 6.6。
- **主推 U11a m40**：硬门仅失 G7（enc_pass）与 G8（下行/统一）；random/roll/cover/S1/canon/real/replay/joints(near≥0.6, fold≤170, kneeC, kneeLead) 均过或接近；**未达目标项**：空抬/early 43/48%、clean 22%、RL clear 1.0cm、full 49%、near .633（目标 .8）、覆盖 85%（目标 90%）、fold 168.9°（目标 ≤165）、前 thigh 1.409/后 1.517（目标 ≤1.35/1.45）。
- **备选 fallback U10a m120**：覆盖 53/60（88%，最佳）、roll p95 19.2°（最佳）、random 19/20；但 real 0|7、replay 未过、near .583 → 只作“覆盖/滚转优先”的回滚，不作统一主候选。
- **备选 alternate U6a m60**（`model/alternate/`；342 obs，无 proprio，最简单）：S1 46/48、canon 8|8、real 8|8、replay nofall、random 19/20、cover 51/60；但 S7 2/16、near .559、kL 1.38%；若主推在 real/replay 上失败，可优先切它（少一层 486 proprio 依赖）。
- **U11a m40 多 seed/回放（C）**：`replay` 3 seeds 的 mixed-gate 均 no-fall（3/3；其中 s0 的 hard-tape、s1 的 stair-tape 各自摔 1 次，单 tape 2/3）；`ff_det` 32/32 成功 0 摔；`ff_jit` 24/32（7 摔）→ jitter/多 seed 仍有波动；**30min 长程进行中/待补**。
- **部署定位重申**：**候选版**；无候选全过 (a) 门；真机只做低速短段（0.30–0.32）带保护首轮；异常即回滚（`rollback/ROLLBACK.md`）；U12/U12b/D12 继续训练以补空抬/clean/RL clear/full/fold/覆盖/下行。

---

## 8. 集成/构建/台架状态（B 23:15 交付细节，如实）
- **C++ 补丁**：`deploy_patch/p3_stair/p3_stair_controller.{hpp,cpp}`（约 740 行；纯 P3；ONNX 输出=最终动作、不重做 EMA/cap；只做 Option A+PD；观测 342/486；IDLE/SETTLE/WALK/STOP；到顶/卡住/L1/急停/tilt→阻尼停；无任何规则抬腿）；`patch_tree_p3.py`（12 处单匹配 hunk；对 1215v1 tree 干净应用，见 `tree_p3_patched/` 与 `tree_p3.diff` 99 行）；`bench_p3_protection.py` 15/15 OK（含 1217 HARD 值复现）；`bench_lowstate_replay.py` DDS 映射 OK、1217 峰值 9/12 HARD（3 次事故可复现；**完整 `low_capture_fast.log` 回放待把 892MB 日志放到可访问路径**——本机只有 300KB 头部样本）。
- **构建未做**：本机无 `onnxruntime_cxx_api.h/libonnxruntime`、unitree_sdk2、ARM64 工具链 → **待部署机 ARM64 构建 + 离线 audit**（`cpro_build.sh` 参考；`cmake -DONNXRUNTIME_ROOT=…` → `ctest` → `--stair-model models/p3_stair/deploy_u11a_m40.yaml --offline-audit`）。
- **publish 接线注意**：1216v3/1217 若含 v449 FSM（alignFront/pivot/hold/resume/hit434/soft447）需另加删除 hunk（1215v1 已核查 0 命中）；publish 的 `SensorState` 目前只有 gyro/quat/q/dq → 控制器 tau 用 PD 估计、temp=0；**实测 tau/temp 保护需 deployer 在 publish `SensorState` 加 tau/temp 并填 `to_stair_sensors`（1 处扩展）**；L1/急停/到顶由 publish X/START + `--stair-cap-seconds 30`/操作员；`kStairFieldSafety`（StairWalk log-only）保留，控制器内按 spec §6 执行更严表。
- **保护表差异（重要）**：控制器默认/yaml 初值有腿速 WARN7/HARD9；**训练策略腿速峰值 10–21 rad/s → 会误停**；本包 `model/*/deploy.yaml` 与 `deploy_patch/deploy_*.yaml` 已改为 **WARN 10 / HARD 18**（轮速 10/15、腿力矩 0.50/0.65×EFFORT、轮力矩 10/14、roll 12/25、pitch 25/40、卡滞/空转/L1/到顶/卡住）；**必须用固件楼梯表 + 1217 回放标定后固化**。若部署机树 `tree_p3_patched/models/p3_stair/` 里仍是旧 yaml，请用本包根 `model/*/deploy.yaml` 或 `deploy_patch/deploy_*.yaml` 覆盖（已同步更新）。
- **回滚**：还原 `as2w_publish.cpp`、`v66.../CMakeLists.txt`，删 `deploy/robots/as2w/p3_stair`、`models/p3_stair`（或回原 1215v1/1216v3 二进制+模型）；见 `rollback/ROLLBACK.md`。
- **U12/U12b/D12**：U12（warm U11a m40；去 prelift/edge；empty 1000；RL×8+clear 800+unload 250+full 800；fold 70/kneeLead −25）运行中；D12（warm A2c m15；下行全随机覆盖）运行中；结果出来按同一矩阵替换包内 primary/fallback。

---

## 9. 最终评分与鲁棒加测更新（C 23:10 版 `DEPLOY_EVAL_MATRIX.md`；`validation/` 已同步）
- **加权总分（0–100；硬门另列）**：**U11a m40 68.4（PRIMARY，硬门 6/8：唯一过 G1–G6，仅失 G7 enc、G8 下行）**；U6a m60 59.8（5/8：✗G6 near .559、G7、G8）；U10a m60 55.5（3/8：fold 后 178.2 fold-hack，不作主）；**U10a m120 50.3（FALLBACK，4/8：✗G1 real 0|7+replay 1/2、✗G6 near .583）**；U11a m60 47.3（3/8）；U8 m60 42.3；U11a m80 41.8；U10a m100 40.4；U10a m80 38.4；A3c 34.9；U9b m40 33.6；U11b m40 32.5；U7d m60 22.5；U11a m100 14.0；U8 m100 6.7。
- **主推 U11a m40 鲁棒加测**：**replay 3 seeds 3/3 全过（succ+no-fall）**；**canonical det 32/32、jitter 24/32**；**10min 长程（20 级窄梯循环）113 cycles / 2 falls**；**rand2 14/20、field 11/12、jitter 9/10**；real FF 输出待补；**30min 长程进行中**（结果出后补 `validation/primary/robust/`）。
- **备选 U10a m120 鲁棒加测**：replay s0✓ s1✗（s2 进行中）；canon/real 多 seed det 16/32（50%）、jit 26/32 → canonical 多 seed 不稳；10min 长程/rand2/field/jitter 进行中。
- **U6a m60**：replay 2/2（s2 已补，3/3 待确认）；可作为“简单 342 obs/canonical-real-replay 优先”的第三选择（但 near .559<0.6、S7 2/16 → C 排为未过门）。
- **结论不变**：**无候选全过门**；主推 U11a m40、备选 U10a m120；交付包=当前最强最鲁棒 + 明确未达项；U12/D12 首轮出来后按同一矩阵替换并更新版本/SHA。

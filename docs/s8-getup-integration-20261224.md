# S8 统一起身接入记录（2026-12-24）

用户提供 P3 的 **AS2W-unified-getup P3 S8**（`getup.hpp` SHA256 `2c1b443e479a7722db7ed8ffec05085e5bdbef1a685c3dfa4684e6f476c4eae1`；反馈控制器，不加载旧起身权重/ONNX；SIM_ONLY，**目前仍不能放行真机**）。

## 已完成：老版本 `as2w_fsm` 的 GETUP 换成 S8

- 新增 `s8_getup.py`（ctypes 包装 C++ 核）+ `s8_capi.cpp`（薄 C ABI）+ `getup.hpp`（交付原件）+ `build_s8.sh`（`g++ -O2 -std=c++17 -shared -fPIC -o libs8.so s8_capi.cpp`；`s8_getup.py` 导入时会自动构建缺失的 `libs8.so`）。
- `as2w_fsm.py`：新增 `GetUpS8(Skill)`；注册表 `"GETUP": GetUpS8(sim, cfg)`（旧 `GetUp` v1.6 类保留源码但不再使用；旧 getup 权重文件未删、不影响）；`switch()` 离开 GETUP 时调 `leave()` 把 `sim.self_stepped` 复位。
  - S8 在 **老 FSM 原生 plant** 上直接运行：`flat/as2w_scene.xml` 本身是 800 Hz（1.25 ms）Euler/pyramidal/impratio1、motor 力矩控制；`FSM._set_plant("GETUP")` 正好保持该 FSM_PLANT；`GetUpS8.step` 每 20 ms 调一次 `tick(q,dq,gravity,gyro)`，每个物理子步（1.25 ms）写 `data.ctrl = S8.torque(j,q,dq)`（内环 58% 力矩限幅/虚拟止挡/速度保护全部来自 `getup.hpp`）。
  - 输入：CANON FL FR RL RR × (hip,thigh,calf) + wheels（与旧 FSM `q16()` 一致）；gravity=`gravity_b()`；gyro=`angvel_b()`；q 先 clamp 到 S8 的关节限幅表（F160/旧模型 calf 下限 -2.768 vs S8 -2.7677 的数值容差）。
  - 流程：CAPTURE→(FOLD/BRACE/UNTANGLE)→RISE→CONFIRM→SOFTEN→HOLD(50/2)；HOLD 连续 2.0 s（up>0.96、站姿偏差<0.30）后自动 `FACTORY_STAND`；最多重试 2 次；41 s STOP→零力矩阻尼（`auto_next` 不切换，保持 GETUP，按 R/8/2 退出）。
  - 键位不变：`1` / 手柄 △ = GETUP；`0`/Select=PASSIVE，PASSIVE 1.2 s 后自动进 GETUP（现在走 S8）。旧 FSM 其它状态/权重/地形/键盘未改。
- 实测（P3，`eval/s8_getup_old_fsm_smoke.log`）：
  - 从站定 `GETUP:4.0,FACTORY_STAND:1.5`：4.0 s → **S8 HOLD**，`z=0.432, upright=0.9999`；→ FACTORY_STAND `z=0.4363, up=0.9999`；重复一次结果一致。
  - `PASSIVE:2.0,GETUP:16.0,FACTORY_STAND:2.0`：2.0 s 时 S8 在 **FOLD**（z=0.2402, up=1.0）；随后 `S8 HOLD stable 2.0 s (up=1.000 dev=0.178) -> FACTORY_STAND`，最终 `z=0.4479, up=1.0`。即老 FSM 的被动摔落→自动起身→站稳链路用 S8 跑通。
- 旧 FSM 中 S8 运行的是**原碰撞对**（未加 S8 包 bench 的额外腿间碰撞对）；S8 包 README 指出原场景腿对腿碰撞不完整，interleg 特殊姿态（烤鸭/交叠等）的 S8 227/228 证据是在其增强碰撞场景下得到的。老 FSM 的 S8 结论只覆盖上面两个 smoke（站定 / PASSIVE 摔落），**不覆盖** S8 包的 228+207 全量特殊姿态。

## 未完成 / 阻塞：新 `unified_fsm` 不能直接装 S8（F160 plant 不匹配）

尝试把 S8 接进新 `unified_fsm.py`（`u` 键 / PASSIVE 时 `8`）并实测，**失败**，已回退（`unified_fsm.py` 恢复为 ctrl_200 版本，78 OK/0 FAIL 的测试状态不变；未在 P3 新 FSM 上启用 GETUP）：

1. **直接在 F160 plant 上跑**：F160 = 27.512 kg、5 ms implicitfast/elliptic/impratio10、armature .01、frictionloss .5/.15；S8 验证 plant = 老 AS2W flat（30.15 kg 含轮、1.25 ms Euler/pyramidal/impratio1、armature/frictionloss 0、不同网格/轮碰撞）。尝试临时切 1.25 ms + Euler/pyramidal/impratio1 + 清 armature/frictionloss（保持 F160 动力学本体）→ S8 仍 `CAPTURE→FOLD→(7.1 s) STOP`（折腿阶段站不起来，z 掉到 .06）。
2. **在 `unified_fsm` 里另载 legacy AS2W 平面模型跑 S8，再交接回 F160**：模型可加载（`env/legacy/as2w_scene.xml`，meshdir 用 `/home/robot/as2w_fsm/flat`；root 关节名为 `floating_base`）；从 F160 READY/被动态复制到旧模型时：
   - 原始 F160 姿态直接复制：S8 `CAPTURE→CONFIRM→FOLD→STOP`（从站定，CONFIRM 2 s 未 quiet）；
   - 加地面边界摆正（二分 root z 到刚好触地、零速度）：S8 从站定 `CAPTURE→0.6 s STOP`；从 F160 PASSIVE 趴地姿态 `CAPTURE→FOLD→STOP`（旧机器人几何与 F160 不同，F160 的被动趴姿/腿角照搬到旧模型不是 S8 的有效初始姿态）。
   ⇒ 新 FSM 的 F160 状态/plant 与 S8 的 valid initial states & 验证 plant 不一致；**不能把 S8 直接当 F160 GETUP 用**。要完成新 FSM 的 S8，需要（二选一）：
   - 在 F160 plant 上重新验证/调参 S8（或生成 F160 同分布的有效恢复初值 → 再验证），或
   - 做“旧模型起身→F160 交接”的专用映射：从 F160 状态映射到旧模型时做接触/穿透校正与 S8 可恢复性判定，并逐例验证（本次两种 seed 都失败，未放行）。

## 结论

- **老版本 `as2w_fsm`：GETUP 已换成 S8，站定 & PASSIVE 摔落恢复两条 smoke 通过。**
- **新 `unified_fsm`：仍无 GETUP（保持 ctrl_200 版本，未改默认/键位/测试）；S8 尝试已回退，留有阻塞记录。**
- S8 是 SIM_ONLY 仿真候选：**仍不能放行真机**（报告：部分交叠瞬时腿间接触 1.8 kN、强推腿速 14.30 rad/s、部分姿态会滚背）；本次未做 CPRO/真机/DDS/LowCmd/部署。

## 交付部署包（2026-12-24，按 Harmony 交付合同整理）

- 位置：`X:\Items\as2w-ultra\04-部署\交付包\20261224_s8_getup_cpp\`；zip `20261224_s8_getup_cpp.zip`（36,448,804 B，SHA256 `3eb1fff581f52aef013c6d3547199ed2a0299e2d5c7aa477d2e25f42dd6a1db6`）；sidecar `.sha256`。
- 参考 `X:\SoftWare\xwechat_files\...\2026-12\交付方模型准备_Harmony - 副本` 的 `README_交付方准备指南`/`MODEL_CONTRACT_模板`/`SIM2SIM_REPORT_模板`/`SHA256SUMS` 格式；含 `task_manifest.json`、`model_contract.md`、`sim2sim_report.md`、`README_交付说明.md`、`原始构建模型包路径_十策略.txt`、`HANDOFF.md`、`check_sample.py`、`source/`（getup.hpp/sim.cpp/replay.cpp/map/scripts/json/audit/tests）、`models/risev64m23000/README.md`（无 ONNX；功能替换策略1 起身）、`evidence/`（reports、audit、tests、check_sample 640 帧 log、视频、海报）、`SHA256SUMS.txt`（46 files verified）。
- **非快路径**：纯 C++ 反馈控制器、无 ONNX/deploy.yaml；`state_machine_changed=true`、`prepost_cpp_changed=true`、`overrides=[]`、`controller_slots=["risev64m23000"]`（功能替换策略1 起身 B#1；base ONNX 保留不加载）。参考 `检查交付包.ps1` 预期 FAIL（`state_machine_changed=true: not a model-only fast-path package`）；须按指南 §10 改 `source/as2w_1219/` 并重编 base/派生版本。
- 摘要证据：`check_sample.py` P3 PASS 640 frames 0.0（`evidence/check_sample_640frames.log`）；sim2sim N/P/W 见 `sim2sim_report.md`（227/228 special+tangles 站稳、224/228 safe；random 180/207 stand、177/207 safe；push 22/22；nudge 8/12；风险和失败见报告）；结论 **conditional**（不得直接真机放行）。
- 全量 648 文件 evidence（npz traces 等）在原 handoff zip `AS2W_S8_controller_handoff.zip` SHA256 `3206343d5300c47f47286c76fe743194ef55ac3ab1b9ff30fd85fc9573dda100`；本包未嵌入全部 npz（仅 reports+audit+tests+视频）。

## 新 FSM 适配完成（2026-12-24 晚）：S8 在 F160 plant 上验证通过 → 已启用

用户指示："新 FSM 的起身另做适配：S8 验证 新 FSM的plant，测试 ok 后启用"。
- **根因（此前失败原因）**：之前两次失败分别把 F160 的求解器/armature/frictionloss 临时改成 S8 老 plant（Euler/pyramidal/impratio1/armature0/frictionloss0）或把 F160 姿态搬到 legacy AS2W 模型。**保留 F160 原生 plant 不动**（implicitfast/elliptic/impratio10、armature .01、frictionloss .5/.15、27.512 kg）才是正确适配方式。
- **适配实现**（`unified_fsm.py`，S8 核心 `getup.hpp` 原样未改，SHA `2c1b443e…`；`s8_getup.py`/`s8_capi.cpp`/`getup.hpp`/`build_s8.sh` 已放回 `unified_fsm/`，`libs8.so` P3 构建）：GETUP 期间只做三件事：(1) `model.opt.timestep = 1/800`（5 ms→1.25 ms；16 子步/20 ms 外环）；(2) 临时把 F160 的 position/velocity 执行器增益清零、`qfrc_applied[dadr] = S8.torque(j,q,dq)`（每物理子步 800 Hz；STOP/速度保护/虚拟止挡/58% 力矩限幅全用 `getup.hpp`）；(3) 离开 GETUP 恢复 dt=5 ms、`_set_gains("f160")`、`ctrl/qfrc/qacc_warmstart=0`。**不改 F160 求解器、不改质量/armature/frictionloss、不做碰撞改动、不加载旧权重/ONNX**。
- **隔离 bench**（`eval/s8_getup_new_fsm/s8_f160_bench.py`；F160 plant + qfrc 力矩）：v0 基线 S8 从 READY → HOLD2s **4.56 s**（z .436）；从 PASSIVE 趴地 → CAPTURE→FOLD→RISE→CONFIRM→SOFTEN→HOLD → **8.04 s**（z .412）；up_min 1.000、retry 0。`v1/v2/v3`（刚性 hold/力矩分数）也通过，但**采用未改的基线 S8**（v0），不引入调参分支。
- **FSM 内实测（`eval/s8_getup_new_fsm/probe_new_s8.log`）**：
  - READY→`u`：CAPTURE(0.02)→CONFIRM(0.82)→SOFTEN(1.38)→HOLD(2.58) → `S8 HOLD stable 2.0 s (up=1.000 dev=0.177 z=0.436)` → FACTORY_STAND；FS 1 s 后 z .455 up 1.000。
  - PASSIVE 2.2 s（z .209）→`u`：CAPTURE→FOLD→RISE→CONFIRM→SOFTEN→HOLD → `S8 HOLD stable 2.0 s (up=1.000 dev=0.193 z=0.412)` → FACTORY_STAND；FS 1 s 后 z .443 up .999。
  - PASSIVE→`8` 同样成功；GETUP 中 `0` → PASSIVE，`model.opt.timestep` 恢复 0.005、`qfrc_applied` 归零、PD 增益恢复（测试断言）。
  - CLI：`--headless --script "PASSIVE:2.2,GETUP:10.0,FACTORY_STAND:1.0" --cmd 0,0,0` → FACTORY_STAND (z .4427, up .9993)；`GETUP:6.0,FACTORY_STAND:1.2` 也通过。
- **代码/交互**：`u` = 起身(S8)；`PASSIVE` 时 `8`/`O`/`○` = 起身(S8)；脚本 `GETUP`；`_enter_getup` 可从 READY/PASSIVE/FACTORY_STAND/行走中进入（行走中会先切换并保持当前姿态）；HOLD 2 s 自动 `FACTORY_STAND`；STOP → `PASSIVE`（保留锁存语义：S8 已停，FSM 进入零力矩阻尼，按 R/lane 重置或 u 重试）；`[keys]` banner 已加 `u=起身(S8)`。`_step_getup` 不读 `root_xyz`（用 `data.qpos[2]`）→ static audit 通过。
- **测试 82 OK / 0 FAIL**（+4 `test_s8_getup`：READY→u；PASSIVE→u；8/O from PASSIVE + 0 cancel restore；CLI smoke）。P3 GUI 重启 `--model ctrl_200 --lane lab`（PID 929496；log `gui_20261224_184414.csv`；0 error）。旧 `as2w_fsm` S8 保持（commit `ee2e6b1`）。
- git tag `unified-fsm-s8-getup-20261224`。

## 摔倒自动起身验证（2026-12-24 晚）：**当前不 OK，未开启自动；保持手动 u/8**

用户问"摔倒自动起身 ok吗"。实测结论：**新 FSM 目前不会自动起身（没有自动触发）；若直接把新 FSM 的摔倒/侧面姿态交给 S8，F160 plant 上恢复不可靠 → 不建议现在开启自动**。

- **新 FSM 机制现状**：`guard`（upright<0.53）→ PASSIVE（零力矩阻尼，保持不动）；不会自动进 GETUP；需按 `u` 或 `8`/`O`（或 CLI `GETUP`）。当前已启用的是 **READY→u** 与 **PASSIVE 趴地→u** 两类已验证路径；**未启用任何自动 fall→getup**。
- **自然行走摔倒测试**（`eval/s8_getup_new_fsm/probe_fall_recovery_walk.log`）：
  - `ctrl_200` flat 满 W+右转 0.8 → t=1.32 s 摔倒（up 0.47, z 0.277）→ 手动 u：CAPTURE→FOLD→BRACE→CENTER→FOLD→BRACE→CENTER… **min_up −0.99，最终 up −0.922、z 0.118（滚到背面），未起身**。
  - `v454` lab 满 W（冲上楼梯）→ t=2.96 s 摔倒（up 0.45, z 0.556）→ 手动 u：CAPTURE→FOLD→BRACE→CENTER→…，22 s 内**未完成**（结束仍 GETUP，up 0.999, z 0.198，滚到腹趴但未 HOLD）。
  - `v454` flat 满 W±转、F160 lab 满 W 6 s：未摔（up 1.0）。
- **合成 roll 摔倒**（`probe_s8_falls_roll_60_180.log`；READY→roll 60/90/120/150/180°→PASSIVE 1.5 s→手动 u）：
  - 给 60/120/150/180°：1.5 s 被动后在背面（up −0.93…−0.99）→ S8 入口 `up < −0.70` **直接 STOP**（→PASSIVE），无主动恢复；
  - 90°：落在侧面（up 0.09, z 0.185）→ S8 CAPTURE→FOLD→BRACE→CENTER→… 循环，最终滚到背面（up −0.98），失败。
- **原因/边界**：
  - S8 设计入口 `up < −0.70` 不启动（"部分姿态会滚到背面"）；F160 的平背/侧背姿态 S8 的 BRACE 未能在 F160 上翻回（其 BRACE 姿态/增益按老 AS2W 30.15 kg 800Hz Euler plant 调过）；F160 27.512 kg、5 ms implicitfast/elliptic + 轮网格/脚架差异 → 侧翻后倾向滚背。
  - 旧 `as2w_fsm`：`PASSIVE` 1.2 s 后**自动** GETUP（S8），已验证从 READY 站定 & PASSIVE 趴地→S8→FACTORY_STAND；但旧 FSM 的"任意摔倒"（侧/背/楼梯）同样未验证（S8 包 special/tangles 227/228 是老 plant + 增强腿间碰撞场景的独立证据，不是旧 FSM 的 guard 摔倒）。
- **要开启自动起身需先做（建议）**：
  1. F160 背面/侧面 fall 的**翻滚预处理**（up≤−0.70 时先滚到侧/腹，再交给 S8；或给 S8 增加 F160 适配的 back-roll/BRACE 姿态与增益）；
  2. 对 F160 常见摔倒姿态（前扑、后仰、侧倒、楼梯绊倒、急转侧翻）批量验证 S8→HOLD→FACTORY_STAND，并测 50 次以上；
  3. 自动触发策略：fall guard→PASSIVE 后等 1.2 s（静止/up 条件）；up≤−0.70 时不自动启动（提示按 R/u）；每回合最多自动 1 次，S8 STOP 后不再自动重试（避免循环）；用户 `0`/Select 手动被动不自动；
  4. 自动恢复通过率/失败日志入 eval，再决定 `auto_getup` 默认开启。
- **当前可用结论**：手动 `u`/`8` 仅 READY 站定 & PASSIVE 趴地两类已验证；**"摔倒自动起身"目前不 OK，未启用**。S8 仍 SIM_ONLY，不可放行真机。

## F160 摔倒自动起身适配第一版：合入并启用（2026-12-24 晚2）

交接：`F160_S8_SIM_ADAPT.zip`（SHA `006e970f…`，63,466 B；`F160_HANDOFF.md`；P3 验证目录 `/home/robot/f160_s8_adapt`，原 `/home/robot/unified_fsm` 未覆盖）。本仓库已合入并覆盖 `/home/robot/unified_fsm/`；原文件备份 `/home/robot/unified_fsm_pre_s8f160_adapt_20261224.tar.gz`。
- 新文件：`f160_roll.py`（背面/侧面翻正预处理：BRAKE→GATHER→BRACE_F0/F1/F2→CENTER_F；固定方向，必要时镜像重试；复用 `Output::torque` 保护；最多 22.4 s；背面不直接进 S8）；`s8_capi.cpp` 增 `f160_ref`（给 Roll 设置 Output target/kp/kd）；`s8_getup.py` 关节限幅对齐后大腿 −1.30；`unified_fsm.py` 增 Roll 接入、自动 guard 恢复、`pending_fall`/`auto_used`、GETUP 内 hip ±0.10、`[F160_METRICS]`。F160 plant 仍原样（仅 GETUP dt 1.25 ms + qfrc 旁路）。
- 自动策略：仅 guard→PASSIVE 触发 `pending_fall`；等 ≥60 帧（1.2 s）且 4 s 内腿速<1.7、轮速<4、角速率<1 时自动 `GETUP`；每次 reset 至多 1 次（`auto_used`）；`u`/`8` 等待中只记 `manual_pending` 不跳过等待；`0`/Select 取消（`pending_fall=None`，保持 PASSIVE）；S8 STOP 回 PASSIVE、手动 `u`/`8` 重试；手动 `u`/`8` 也经 Roll。
- 独立复验（`eval/s8_getup_new_fsm/f160_adapt/verify_adapt_ours.log`）：`CANCEL OK`；27 组 roll ∈ {±60,±90,±120,±150,180} × pitch ∈ {0,±25} 全部 `RESULT` ok（自动进入 FS 并保持 1 s；enter=1；首次 GETUP ≥1.2 s）；峰值力矩比例 57.17%，最大腿速 3.73 rad/s，15 组原始关节角越界（最大 0.00210 rad），clip 0。`adapt_probe_falls.log`：手动 roll 5/5（60–180° → FS z .408）；`adapt_probe_fallw.log`/`adapt_probe_auto.log`：自然两摔（ctrl_200 flat hard turn t=1.32 s；v454 lab 冲楼梯 t=2.96 s）自动恢复 FS（z .407/.408, up 1.000）；`adapt_probe_new.log`：READY/腹趴对照通过。
- 测试 **85 OK / 0 FAIL**（+3 `test_s8_auto_fall`：roll150+pitch25 自动恢复（entry=1, first=58 帧+guard, FS 保持 50 拍）；自然两摔自动恢复；`0` 取消自动后手动 `u` 经 Roll 恢复 roll180）。static audit 仍通过。
- **安全边界（未放行真机）**：27 组中 15 组轻微原始关节角越界（最大 0.00210 rad）；自动楼梯例 0.00464 rad、腹趴对照 0.00814 rad；峰值 57.17% 额定、最大腿速 3.73 rad/s；未重测旧 S8 全量随机关节/强推库；未验证真机。仅 SIM_ONLY。
- P3 GUI 重启：`--model ctrl_200 --lane lab` → PID **951915**，log `logs/gui_20261224_190104.csv`，0 error；banner `u=起身(S8)`。git tag `unified-fsm-s8-f160-auto-20261224`。

## 起身逻辑换成 S8_live_audit/fast 候选（2026-12-24 晚4）

用户交付 `C:\Users\YuTao\Documents\ChatGPT\as2w\S8_live_audit\fast\S8_fast_sim_only.tgz` + `NOTES.md`，要求"将起身逻辑换成这个"。已合入新 `unified_fsm`（P3 `/home/robot/unified_fsm` 覆盖；旧 `as2w_fsm` 的 base S8 未动）。详见 `unified_fsm/S8_FAST_README.md`。
- `getup.hpp` = fast.hpp（SHA `6bb0684d…`，由 fast/build.py 从 base `2c1b443e…` 生成）；base 保存为 `getup_s8_2c1b443e.hpp`。新增 `s8_fast_drive.py`（`drive.py` port：cap 30/30/40/4 Nm、slew 1.5/0.35、ref slew 1.75 rad/s、限位推离、轮阻尼 -.55v、膝卸载、invalid/speed/power/oscillation/limit latch）。`_step_getup`：READY/腹趴 = fast.hpp Output + FastDrive + knee unload(≤200 ms, 100/5, lo+.16) + static-load comp(CONFIRM→SOFTEN/HOLD)；**背面/侧面/仍运动摔倒** = f160_roll 预处理 + fast S8 用 f160_ref+fast.hpp 旧 torque limiter（保留此前 27/27；FastDrive 的严格 limit latch 在 Roll→S8 瞬态会因 >0.02 rad 过冲误触发，故该路径不用 Drive）。entry 已越限时 auto initial envelope。**未在 FSM 加人工延迟队列**（零延迟 sim；handoff 8–10 ms 队列留在 matrix.py）。
- 独立复验：`eval/s8_getup_new_fsm/fast_probe_new.log`（READY HOLD 1.56 s/FS；PASSIVE UNLOAD 2.22→HOLD 5.74→FS z .450；peak .167/.221, speed 1.39/1.74, over 0/.00814, clip 0）；`fast_probe_falls.log`（手动 roll 5/5→FS；peak ≤.566, speed ≤3.63, over ≤.00382, clip 0）；`fast_verify_adapt_27.log`（27/27 + CANCEL OK；peak .5717, speed 3.73, over max .00210, clip 0）；`fast_probe_auto.log`（ctrl_200 flat 摔 t=1.32→FS z .417 peak .548/speed 3.40/over 0；v454 lab 摔 t=2.96→FS z .444 **peak .5/speed 5.70/over .00323/clip 618**, min_up −.63）；`fast_unified_test_86.log`（86 OK/0 FAIL）。handoff `verify.py`（P3 /home/robot/s8_fast_YWq9）：main 165/165、unseen 42/42、base 4/6、extra 6/12、boundary 7/12、extended 1/6（与交付日志一致）。
- **边界**：候选 README 明示 **验收未通过、SIM ONLY**；drive.py 是仿真本地保护模型（无电流环/总线延迟/丢包/传感滤波/真机写入）；8–10 ms 延迟队列验证在 handoff matrix.py，FSM 零延迟结果不等价；extra 持续推 0/6、extended 1/6；FSM lab 自动案例 speed 5.70 rad/s、clip 618、over .00323 rad，均不能作为真机安全依据。**不得放行真机**。旧 `as2w_fsm` 未改。
- P3 GUI 重启（默认 ctrl_200，`--lane lab`）：PID 1144789，log `logs/gui_20261224_205459.csv`，0 error；banner `u/自动=S8 fast 起身`。tag `unified-fsm-s8-fast-20261224`。

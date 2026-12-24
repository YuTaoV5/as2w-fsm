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

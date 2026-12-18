# PROPRIO_OBS_SPEC — U8 本体感觉观测扩展（24 维/帧；obs 486 @6 帧；B，2026-12-17 21:05 定稿）

> 背景：U7（342 obs + 事件奖励）m20–m100 空抬率 41–44%、RL flex 0、RR 空抬 70–92% 未学成；U7b（A3c 起点、jam_brake=0）空抬 30–39%、RL 0、m60 最早 30.3%；U7c（U6c 起点）m20 空抬 47%、RL flex 4.0（首次>0）。→ **U8：342 + 24 本体感觉特征（486 @6 帧；648 @8 帧可选）**。
> **硬边界（用户 20:10/20:55）**：新增特征**只允许机器人可实测/可估计**（IMU、关节 q/dq、轮速、指令、上一动作、**实测 tau / PD 估计 tau**、腿 FK 抬升估计、时间计数）；**不得含台阶位置/踏面/级数/沿口距离/高度图/地图**；**仿真与真机同公式**；控制器同步实现；仅作策略输入（奖励仍可用仿真几何）；**不生成抬腿时机/规则**。白名单后处理（EMA/轮 cap/Option A/安全停）可加入训练；抬腿决策仍由策略学。

## 1. 特征（每轮 6 维 × 4 轮 = 24；轮序 FL/FR/RL/RR；已实现于 `strict_env_flat_multicmd.py::_proprio_step()`）
| # | 名称 | 公式（仿真=真机） | 归一化/clip |
|---|---|---|---|
| 1 | `slip` | `slip_i = (u_i − dq_wheel_i)/10`；`u_i = 10·a_wheel_req_i`（**请求**轮速 rad/s = policy 轮输出经 clip/EMA 后、**cap 前**；env 存 `_wheel_req`）；`dq_wheel_i`=实测轮角速度 | `/10`；clip [−2,2] |
| 2 | `blocked_dur` | `blocked_i = (u_i>0.5) & (dq_i<0.5·u_i) & (u_i−dq_i>0.25)`；`bd_i`=当前连续受阻时长（s），未受阻=0（累积，上限 1.0s）；归一 `bd/0.5` clip [0,2] | `/0.5`；clip [0,2] |
| 3 | `tau_wheel` | **PD 估计**（控制器/仿真同式）：`tau_i = clip(KD_WHEEL·(u_i − dq_i), ±15)`（KD=2）；实测 tau 对齐后可用 LowState 轮 tau（见 §2） | `/15`；clip [−2,2]（`tau/15` = Nm/15，±1 对应 ±15 N·m=foot EFFORT） |
| 4 | `lift_fk` | 轮底在**机身坐标**高度相对默认站姿：`z_i = th_off_i·sin(qh_i) − 0.212·cos(qt_i) − 0.212·cos(qt_i+qc_i) − 0.086·cos(qh_i)`；`th_off = +0.1054`(FL,RL)/`−0.1054`(FR,RR)；`h_i = z_i + 0.45073`（m）；**纯腿 FK（URDF 常量），非地形高度** | `/0.10`；clip [−0.5,2.0] |
| 5 | `t_since_lift` | 自该腿上次"抬升开始"（`h_i` 由 <2.5cm 上穿 ≥2.5cm）以来时间（s）；**上限 1.0s**；本回合未抬过=1.0 | `/1.0` → [0,1] |
| 6 | `t_since_blocked` | 自该轮上次"受阻"（blocked 为真）以来时间（s）；**上限 0.5s**；受阻中=0；未受阻过=0.5 | `/0.5` → [0,1] |
- 布局（帧 57→81）：`frame[0:57]` 原 57 维不变；`frame[57:81]` = `[slip×4, blocked_dur×4, tau_wheel×4, lift_fk×4, t_since_lift×4, t_since_blocked×4]`（各块轮序 FL/FR/RL/RR）。实现见 env `_proprio_step`/`_frame`；contract `PROPRIO_DIM=24`、`FRAME=81`。
- **leg tau**（hip/thigh/calf，LowState tau 可直接用）**不进 obs**，用于**保护表/受阻校验**（§2）；后续如需可加 12 维（obs 558）。
- 提示：t_since_lift/blocked 截断 1.0s/0.5s；lift 阈值 2.5cm（C event 3cm，验收注明敏感性）。

## 2. tau 与 LowState 顺序（用户 20:55 明确）
- **LowState**（`low_capture_fast.log` 500Hz）：逐电机 `q/dq/ddq/tau/temp`（m0–m15）；**官方 DDS 序 = [FR, FL, RR, RL | wheels FR, FL, RR, RL]**（m0–2=FR 腿 hip/thigh/calf；3–5=FL；6–8=RR；9–11=RL；12=FR_wheel,13=FL_wheel,14=RR_wheel,15=RL_wheel）；无逐电机电流（`low_protection` 整机 motor_a）。
- **→ POLICY 映射**（leg-major FL/FR/RL/RR h,t,c + wheels FL,FR,RL,RR）：
  | POLICY idx | 关节 | LowState DDS idx | sensor_q type-major idx（若用日志 type-major） |
  |---|---|---|---|
  | 0,1,2 | FL hip/thigh/calf | 3,4,5 | 0,4,8 |
  | 3,4,5 | FR | 0,1,2 | 1,5,9 |
  | 6,7,8 | RL | 9,10,11 | 2,6,10 |
  | 9,10,11 | RR | 6,7,8 | 3,7,11 |
  | 12,13,14,15 | wheels FL,FR,RL,RR | 13,12,15,14 | 12,13,14,15（q 忽略/置 0；dq=实测轮速） |
  - **bench 必须用 `low_capture_fast.log` 校验**（q/dq/tau 逐电机 → POLICY → obs，与仿真/参考一致）；两表并列，按实际控制器接口选。
- **tau 公式（仿真=真机）**：优先 `tau_est = clip(KP·(q_des−q) + KD·(dq_des−dq), ±EFFORT)`（q_des=q_default+0.25a；KP_LEG=55/KD_LEG=2；轮 KP=0/KD=2、dq_des=10a；EFFORT hip60/thigh60/calf90/foot15）——控制器与仿真都能算。LowState 实测 tau 用于 **bench 对齐**（轮实测 ~7 N·m ↔ PD 估计 2·(u−dq)；FIELD 轮 tau≈15 是 PD/上限量，**保护注明"实测 tau 或 PD 指令"**）；腿实测 tau 用于保护（1217 HARD 42.6/58.2/43.1，按 EFFORT 0.65×：hip/thigh 39、calf 58.5 → 复现）。
- **U8 首轮 tau_wheel = PD 估计**（与真机控制器同式；实测 tau bench 对比后再决定是否切实测版）。

## 3. 观测布局与历史 / ONNX / 部署同步
- 默认 **6 帧 → 486 维**（U8a）；评估 **8 帧 → 648**（U8b，`--obs-history 8`）；最新帧在前；复位用首帧填充；噪声部署 0（训练沿用噪声/新维 0）；clip ±100。
- **ONNX 输入 [N,486]**（或 648）；`deploy.yaml observation_size 486 / history 6`；控制器 obs 构造 + `_proprio_step` 同式；C harness `OwnObserver` 同式（MuJoCo FK 用同 URDF 常量）；**旧 342 模型不兼容**（保留回滚）。
- **warm-start**：`--obs-proprio 1` 时 train 自动扩展 342 ckpt 首层（新列零初始化）：`estimator.encoder.0`（按帧映射 57→81，每帧 57 旧列+24 零列）、`estimator.target.0`（[grav3,cmd3,prop48,new24,linvel3]）、`actor.0`（[obs81,vel3,lat16]）、`critic.0`（[frame81,linvel3,dist3,heights187,cf12]）；`optimizer_state` 丢弃（fresh optimizer）；anchor/teacher 需同 obs 维（U8 首轮关）。
- **U8 训练配置**（`run_p3_U8.sh`）：warm U6d m20（342 ckpt 扩展到 486；锚 0 关）；完整几何（tread 0.30–0.90、n 2–9、h 0.10–0.20、宽 1.6–4.0、μ 0.5–1.1、yaw 0–15/横向 0.02–0.20、起步更近、cmd 0.32–0.40）；**episode 1400 步=28s**（长梯 n 8–9 可到顶）；canon 30%+随机 55%+flat 15%；U7d 奖励（空抬 500/空折腿 200/重复 200/RL×3/win 0.15/far 0.10 等）；jam_brake=0；seed19；150 it save20；LR 2e-6；cap 0.5。

## 4. 验收增量（C；`event_lift.py` + `EVENT_LIFT_GATE.md`）
- 空抬率（目标 ≤10–15%）、空折率、每级每腿抬次（≈1）、反应（≤0.2–0.25s）、**提前抬率 vs 触后抬率**（early/contact；目标 early→近 0、contact↑）、**RL flex>0 且与 RR 同量级（RL 各自抬）**、face/edge、lastClear/L4、roll/yaw/横漂/轮滑、S1/canonical/real/replay；长踏面随机（0.30–0.90×n2–9×宽1.6–4.0×高0.10–0.20）与现场近似（8–9 级×0.5–0.7×3–4m×12–15cm）。
- **自主性/消融**：std vs raw/no_ema/no_cap/no_soft；U8 新增特征仅输入；`policy_autonomy` 标志；bench：同 q/dq/action 序列下 sim vs C harness 24 维逐维一致（≤1e-5）；LowState tau/DDS 映射回放校验。
- 与 U6a/U6c/U7/U7b/U7c/U7d 基线对比（`EVENT_LIFT_GATE.md`）。

## 5. 实现状态（2026-12-17 21:05）
- [x] contract 动态 obs（342/486/648；PRIV 262/286）；cmdblind mask 动态（18 masked/468 visible）
- [x] env `_proprio_step`（slip/blocked_dur/tau_wheel/lift_fk/t_since_lift/t_since_blocked）+ `_frame` 追加 + `_wheel_req` 捕获 + episode-relative mature/cmd_dist
- [x] train：`--obs-proprio/--obs-history/--episode-steps` + 首层扩展（WARM_EXPAND）+ cfg obs/episode
- [x] U8 smoke 通过（`MASK OK: 18 masked, 468 visible`；`WARM_EXPAND enc 342 -> 486`；TRAIN_EXIT=0）
- [ ] C harness 24 维实现 + 逐维对齐（需 C 同步：FK 常量、tau 公式、blocked/lift 阈值、时间截断）
- [ ] 控制器 obs 构造 24 维（Python 参考实现待写 `stair/deploy_patch/`）+ deploy.yaml 486 + ONNX 导出/SHA
- [ ] 若 24 维仍不足 → 加 leg tau（12 维，obs 558）或历史 8 帧（648）

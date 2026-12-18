# REAL_ROBOT_INTERFACE_SPEC — P3 新楼梯模型接入真机五阶段链 strategy 5 / 保护表（B，2026-12-17 20:40 修订版；按 Lead 20:14 + C 审阅 8 项修订）

> 用户 20:06/20:10 授权并硬约束：**允许改五阶段链 strategy 5 与保护表、接入 P3 模型**；**"遇立面再抬、不节奏抬腿"只能由策略本身 + 一定标准安全后处理实现；禁止控制器/FSM/环境用规则触发抬腿（受阻→抬腿、相位/步频、按踏面/级数切换、脚本化 leg lift）；观测只允许本体感觉/可测估计，不得喂台阶几何/地图**。
> 状态：**部署源码不在这台机**（`as2w-onepolicy-staging` 只有 sim/模型；五阶段 C++ 构建树在部署同事处）→ 本 spec + 新控制器补丁/干跑计划先行；编译/上机待部署同事/用户。配套：`acceptance/REAL_ROBOT_ACCEPTANCE.md`、`REAL_ROBOT_1217_DIAG.md`、`REAL_ROBOT_SPEC_REVIEW.md`、`EVENT_LIFT_GATE.md`、`OBS_AUTONOMY_CHECK.md`。

## 0. 边界（审阅项；违反即阻断）
> **21:50 重大修正（Lead）：ONNX 已把腿 EMA(α=0.60) 与轮速 cap（action ±0.5813953）烘进图**（`export_onnx.py::Export.forward`；`export.json` 有 `leg_action_alpha:0.6`、`max_wheel_action_abs:0.5813953`；轮输出实测 max=0.5813953）。**控制器禁止再 EMA/再 cap（双 EMA 陷阱）**：正确链路 = **ONNX 输出（已含 clip±100 + 腿 EMA + 轮 cap）→ Option A 相位软限位（腿）→ 最终动作 → PD**；`last_action`=最终动作（软限位后）；**U10+ `wheel_req` = 10·ONNX 轮输出（cap 后）**（训练 env 已改为 cap 后捕获；U8/U9/U9b 旧特征用 pre-cap，部署请用 U10+）。**C harness 旧数字含双 EMA 偏乐观**（Lead 已修 harness_mj，C 重跑）：单 EMA 修正下 U8 m60 random 19/20→**15/20**、空抬 32.6→**45.7%**、early 31.7→**51.4%**、roll 8.8→**22.0°** → 候选选择/排序以修正版为准；训练侧单 EMA 不变；单 EMA 下若更抖 → 训练加 roll/fall/平滑/降 cmd（不得靠部署再加 EMA）。
> **21:30 语义修订（Lead；用户原话"遇到立面再抬，不节奏抬腿"）**：目标不是"先抬后碰/face_push=0"，而是——① 踏面上/远离立面**不抬**（空抬/提前抬罚）；② **遇到立面（轮顶到/受阻/到沿口）→ 该腿立刻抬**：**允许先接触立面**（首次 face 接触不算错），但必须**快速抬升、不拖不滚上**：`contact→lift ≤0.1–0.2s`、`face_push ≤2–3 帧（40–60ms）`、`drag=0`、越沿前轮底先抬过上级踏面 ≥4–5cm、滚上（roll-up）=0；③ 每条腿独立（RL/RR/FL/FR 各自），**RL 必须抬**（flex>0、clear≥4–5cm）。**部署边界不变**：抬腿仍完全由策略决定；控制器只 obs→ONNX→标准解码→EMA/cap/Option A/安全停；观测仍仅本体感觉（U8 24 维不喂几何）；验收给"原始策略+消融"；指标改 `ENCOUNTER_LIFT_GATE`（空抬/early、contact→lift、face_push 帧、drag/roll-up、越沿 clear≥4–5cm、每级每腿各抬一次、RL/RR 各自；first_kind 仅描述；原 strict 保留参考）。
1. **抬腿时机/是否抬/哪条腿抬 = 完全由 P3 策略输出决定（端到端）**。控制器/FSM 只做：obs 构造（本体感觉）→ ONNX 推理 → 标准动作解码 → **允许的后处理**：① 腿动作 EMA（α=0.60）② 轮速 cap（0.50 m/s → ±5.814 rad/s）③ Option A 相位软限位（前严格/后放宽）④ 倾角/保护安全停 ⑤ 到顶/卡住安全停（仅停止/退出/限幅；**不参与抬腿**）。
2. **禁止**：v449 FSM 楼梯辅助（`alignFront/pivot/hold/resume`、`hit434/soft447`、任何相位抬腿/对齐逻辑）参与或生成动作；"受阻→抬腿"规则；相位/步频/交替腿；按踏面/级数切换步态；**训练 env 侧动作改写**（见 §3.6：`stair_jam_brake`/`stair_wheel_brake` 必须 0；U7b/U7c 已 0，U7 含 jam_brake=1.0 仅作对照不作候选）；五阶段链的阶段切换也不得改抬腿。
3. **观测只允许本体感觉/传感器 + 指令 + 历史/上一动作**：IMU（角速度/投影重力/姿态估计）、关节位置/速度、轮速、指令、上一动作；**不得喂台阶位置/踏面/级数/沿口距离/高度图/地图**（奖励可用仿真几何作训练信号，部署不喂）。先交 **342 obs 不变 + 事件奖励**；若 U7 空抬率/反应不达标再扩本体感觉特征（轮滑移/受阻、关节力矩或电流估计、抬升估计、时间自上次抬腿），扩展需 retrain + spec 增量 + bench。
4. **验收必须给"原始策略（仅标准安全滤波）"结果**；并做消融：关闭 EMA/cap/Option A 软限位（`event_lift.py --ablate std|no_ema|no_cap|no_soft|raw`）与关闭保护，空抬率/每腿抬次来自策略且稳定；**不得用后处理伪造指标**。
5. **v449 现状与差异**：`policies/v449_deploy.yaml`（v449-l28-d6-r1，obs 342+memory 4，FSM strategy 5，action_scale hip 0.125/thigh-calf 0.25/wheel 5）**不适用于 P3**；P3 = 342 obs、无 memory、无 FSM；腿全部 0.25、轮速度目标 10·a；wheels damping=2（v449 yaml=1 是旧值）；diff/回滚点见 §7。

## 1. 模型与文件
- ONNX：`stair/weights/<候选>/onnx_m*/policy.onnx`（输入 `obs` float32 `[N,342]`；输出 `action` float32 `[N,16]`；无 memory/hids 输入）；SHA256 见 `stair/DELIVERABLES.md §6`（完整值 `sha256sum`）。
- deploy.yaml：P3 模板 §8；候选待 U7/U7b/U7c 收敛 + C 事件门（空抬≤10–15%、每级每腿 0.7–1.3、RL/RR 各自抬、反应≤0.25s、消融 std/raw 一致）+ 保持项（随机/现场≥90%、roll≤15/yaw≤15/横漂≤0.35、face/edge 改善、L4 clear≥4、S1/canon/real/replay）后选定；**1217 是 v449（memory/FSM）与 P3 非同类，并列不直接比**。

## 2. 观测（342 = 6 帧 × 57；最新帧在前；每帧 20ms；噪声部署=0；clip ±100）
| 段 | 维 | 训练定义（`_frame()`） | 部署计算 |
|---|---|---|---|
| 0–2 | 3 | `ang_vel_b × 0.25`（body frame） | IMU gyro ×0.25 |
| 3–5 | 3 | 投影重力（body frame） | IMU 姿态/加速度估计 `g_b`（单位；静止校验） |
| 6–8 | 3 | `command[:, :3] × (2, 2, 0.25)` | 楼梯：`(2·vx_cmd, 2·clip(wrap(yaw_ref−yaw), ±1.0), 0.25·wz_cmd)`；**直行 `wz_cmd=0`、`yaw_ref=初始台阶轴/0`**（训练 82% 直行+18% 转向 0.15–0.30，直行 wz=0 可接受）；平地：`(2vx,2vy,0.25wz)` |
| 9–24 | 16 | **`dof_err = q − q_default`**（**POLICY_ORDER**；轮 q 置 0） | 编码器 q → POLICY_ORDER（§2.1）− default；轮位置置 0（**不喂累计大数**） |
| 25–40 | 16 | `dq × 0.05`（POLICY_ORDER；轮 12–15=**实测轮角速度** rad/s） | 编码器微分/轮速；POLICY_ORDER |
| 41–56 | 16 | **上一动作 = 最终施加 action**（clip→EMA→cap→Option A→jam/wheel_brake 后） | 上一步最终 action；首步=0 |
- 6 帧历史最新在前；复位用首帧填充；`CLIP_OBS=100`；**dof_err 符号是 `q−q_default`**（obs），PD 里的误差是 `q_default−q`（§3.5），两者勿混。
### 2.1 关节顺序映射（**关键：policy 是 leg-major；真机有两种 LowState 视图：DDS 逐电机序 与 sensor_q type-major 序；勿假设同序**）
- **DDS 逐电机视图**（`low_capture_fast.log` 500Hz：m0–m15 含 q/dq/ddq/**tau**/mode/temp；无逐电机电流，`low_protection` 整机 motor_a）：**官方 DDS 序 = [FR, FL, RR, RL | wheels FR, FL, RR, RL]**（m0–2=FR h,t,c；m3–5=FL；m6–8=RR；m9–11=RL；m12=FR_wheel，m13=FL_wheel，m14=RR_wheel，m15=RL_wheel）。
| POLICY idx | 关节 | DDS idx（推荐） | sensor_q type-major idx（日志视图） |
|---|---|---|---|
| 0/1/2 | FL h/t/c | 3/4/5 | 0/4/8 |
| 3/4/5 | FR h/t/c | 0/1/2 | 1/5/9 |
| 6/7/8 | RL h/t/c | 9/10/11 | 2/6/10 |
| 9/10/11 | RR h/t/c | 6/7/8 | 3/7/11 |
| 12/13/14/15 | wheels FL/FR/RL/RR | 13/12/15/14 | 12/13/14/15（q 置 0；dq=实测轮速） |
- **tau 可用**：腿/轮逐电机实测 tau（LowState）；**U8 特征/保护用 `tau_est = clip(KP·(q_des−q)+KD·(dq_des−dq), ±EFFORT)`（控制器/仿真同式）或实测 tau**（bench 对齐；轮实测 ~7 N·m ↔ PD 2·(u−dq)；FIELD 轮 tau≈15 为 PD/上限量 → 保护注明"实测 tau 或 PD 指令"）；U8 首轮 tau_wheel=PD 估计。

### 2.1b 关节顺序（type-major 旧说明，保留）
三种顺序（`contract.py`）：**POLICY_ORDER**（策略/obs/动作/部署合同，leg-major）：`[FL_h,FL_t,FL_c, FR_h,FR_t,FR_c, RL_h,RL_t,RL_c, RR_h,RR_t,RR_c | FL_w,FR_w,RL_w,RR_w]`（轮 12–15）；**URDF_ORDER**（资产内部）：`FL(h,t,c,foot), FR(...), RL(...), RR(...)`（轮 3,7,11,15）；**ISAAC_ORDER / LowState 1217 `sensor_q`/`dq`（type-major）**：`[hip FL,FR,RL,RR | thigh FL,FR,RL,RR | calf FL,FR,RL,RR | wheel FL,FR,RL,RR]`。
| POLICY idx | 关节 | LowState idx（type-major） | 备注 |
|---|---|---|---|
| 0 / 3 / 6 / 9 | FL/FR/RL/RR hip | 0 / 1 / 2 / 3 | default −0.15/+0.15/−0.15/+0.15 |
| 1 / 4 / 7 / 10 | thigh | 4 / 5 / 6 / 7 | default 0.60 |
| 2 / 5 / 8 / 11 | calf | 8 / 9 / 10 / 11 | default −1.20 |
| 12 / 13 / 14 / 15 | wheels | 12 / 13 / 14 / 15 | **q 置 0；dq 用实测轮速**（rad/s）；q 位置累计大数忽略 |
- 部署实现：`policy[k]`（k=0,3,6,9 → LS[k]；1,4,7,10 → LS[4+(k−1)/3?]）按上表硬映射；**bench 必须校验**：同 q/dq 输入下 LowState→POLICY→obs 与 C harness/sim 一致性（逐维）；**勿假设 LowState 与 v449 yaml `joint_names` 同序**（v449 yaml 是 leg-major，LowState 是 type-major）。
- 动作反向：policy action 0:12 → 腿（POLICY_ORDER）；12:16 → 轮（同序），无需转 URDF（如控制器电机表是 type-major，按上表逆映射并在 bench 校验）。

## 3. 动作解码（16 维；POLICY_ORDER）— **21:50 修正：ONNX 输出=已 EMA+轮 cap；控制器只做 Option A→PD**
1. **ONNX 输出（已烘入图）**：`a = net_out`（图内已 `clip(±100)`→腿 EMA `0.60·a_raw+0.40·prev_last_action`（`prev`=obs last_action[41:53]，即上一步**最终**动作）→轮 action `clamp(±0.5813953)`）。**控制器禁止再 clip/EMA/cap**（双 EMA 陷阱；`export.json` 校验 `leg_action_alpha=0.6`、`max_wheel_action_abs=0.5813953`）。
2. **轮 action 语义**：ONNX 轮输出 `a_wheel∈±0.5813953` → `vel_target = 10·a_wheel`（=±5.814 rad/s）；**不再做 ±5.814 的 action cap**（cap 已在图内，单位是 action）。U10+ `wheel_req`（U8 特征/受阻）= `10·a_wheel`（**cap 后**）。
3. **Option A 相位软限位**（q 空间限幅后转 action；**控制器唯一动作改写**）：
   - 前腿 FL/FR：**swing** thigh≤1.20、calf≥−2.65；**stance** thigh≤1.30、calf≥−2.72。
   - 后腿 RL/RR：**swing** thigh≤1.35、calf≥−2.85；**stance** thigh≤1.40、calf≥−2.90。
   - `a_cap = (limit − q_default)/0.25`；按行 clip（thigh 上限、calf 下限）。q_default：thigh 0.60、calf −1.20。
   - **训练判定**：`contact.norm > 5N` → stance，否则 swing。**部署无脚端力传感器 → 用本体感觉代理**（见 §3.6）；**bench 必须对比代理 vs contact 的动作差异/触发率**；代理可选：① 轮端 FK 估计轮底高度（由 q 计算，允许；抬离 >2.5cm → swing）② 轮力矩/电流估计 + 轮速跟踪误差（低载/滑移 → swing）③ 保守：**默认 stance 限位 + 上述代理进 swing**（stance 更宽；默认 stance 可保留策略原始输出；若代理不确定 → 用 stance）；**禁止用台阶几何判 swing/stance**。
5. **PD / 电机**：`a_final` = Option A 限位后的动作；`last_action = a_final`（下一步 obs[41:57]）；`q_des = q_default + 0.25·a_final_leg`（全部腿 0.25）；`tau_leg = KP_LEG·(q_des − q) + KD_LEG·(0 − dq)`（= `55·(a_scaled + q_default − q) + 2·(0 − dq)`）；**KP_LEG=55、KD_LEG=2**；**轮：速度目标 `vel_ref = 10·a_wheel` rad/s（已 cap ±5.814），KP_WHEEL=0、KD_WHEEL=2**（native velocity servo；对应 yaml damping=2）；**EFFORT 限幅：hip 60 / thigh 60 / calf 90 / foot 15 N·m**；tau clip 到 EFFORT。
6. **bench 校验（21:50）**：控制器 `a_final` == ONNX 输出 + Option A 限位（逐步 ≤1e-5）；轮 `vel_target = 10·ONNX_wheel`；**禁止双 EMA**（消融：ONNX 后不再 EMA → 与 C 单 EMA harness 一致）；`last_action`=a_final；用修正版 C harness（`harness_mj.py` 单 EMA）复评所有候选（旧双 EMA 数字作废）。
7. **动作级 assist 核对（部署/训练都必须为 0）**：`stair_jam_brake=0`（U7b/U7c 已 0；**U7 含 1.0 仅对照，不作候选**）；`stair_wheel_brake=0`；`legmode_*`=0；`lift_mutex`=0；`lift_bonus`=0；`wheel_lift`=0；`ref_track`=0；`flight_practice=False`（`flight_lift_progress_scale` 仅在 flight_practice 分支生效，关闭即无效）；`stair_center_ctrl=0`（command[1]=2·clip(wrap(0−yaw),±1)，无 y 项；`stair_center_k_y=1.2` 未用）。**若任何 assist ≠0 → 该 run 不作"纯策略"候选**。
7. **时序**：`step_dt=0.02s`；`DECIMATION=4` 物理子步（`dt=0.005s`）；训练有随机子步延迟，**部署 deterministic → 延迟 ds=0（动作整步生效）**；`last_action` 更新为最终施加 action。
8. 参考实现：`stair/stacks/p1-stair-armA3b-stack/strict_env_flat_multicmd.py`（`_pre_physics_step`/`_apply_action`/`_frame`）；C `acceptance/harness_mj.py`（MuJoCo 复刻）；`contract.py`（常量/顺序）。

## 4. 初始化 / 命令 / 到顶
- 初始站姿：`q_default = [hip −0.15, thigh 0.60, calf −1.20]`（FL/RL hip −0.15；FR/RR +0.15）；轮 0；root 高 ≈0.456m；**settle：零命令 50 步（1.0s）**（C 评测 30 步=0.6s；bench 统一并记录，建议真机/bench 用 50 步，复现对照时注明差异）。
- 摆放：第一级立面前 ≈0.9–1.0m（canonical 1.0m）、朝向台阶轴（偏航 ±5–10°）；**vx 命令 0.30–0.38，建议 0.32–0.35 起步**；`yaw_ref=初始台阶轴`（IMU yaw；heading-hold 由策略执行，**控制器不写航向环**）；`e_yaw=clip(wrap(yaw_ref−yaw), ±1.0)`（**bench 用 ±1.0**；C 评测 ±0.6 仅 |yaw|>34° 有差，注明）。
- **到顶检测（自适应；只用于安全停/退出，不参与抬腿）**：不可固定 N=8–9（U7 随机 n4–9；现场 8–9）→ 组合证据：IMU pitch 回平（|pitch|<8° 持续≥0.3s）+ 前向位移/时间阈值（可现场配置）+ 轮空转/无进展 + 可选轮速积分/高度估计（仅 STOP 弱证据）；到顶 → 减速停稳 → HOLD/EXIT（防过冲/平台侧翻）；到顶后 tilt/roll 超阈按保护表。**任何依赖台阶几何的信号只可作 STOP 弱证据，不进策略、不参与抬腿**。

## 5. 卡住 / L1 / 防二次跌倒（仅安全停）
- 卡住：WARN：前向位移 <0.10m/1.0s 或 轮空转>0.7m/s 持续>0.5s 且机体速度<0.05；HARD：<0.15m/2.0s 或 连续 2 次重试失败 或 空转>1.5s + 无进展 → 停/退出（**不得改抬腿规则**）。
- L1/急停：松 L1 → 立即停输出+阻尼保持/安全停（1217 6/6 由 L1 结束）；短按/长按分级；退出不自动重启。
- 防二次跌倒：到顶/卡住/退出先降速/柔停、保持站姿阻尼；不允许骤停致前倾/后仰。

## 6. 保护表（按关节额定力矩重标 + 对齐 1217 HARD/WARN；**只停/限幅/降速，禁止抬腿/相位触发**）
**1217 实测 3 HARD 值**（同批 3 行，列：腿速 9.67/4.72/9.51 rad/s；轮速 24.37/7.14/15.97 rad/s；腿力矩 42.6/58.2/43.1 N·m；轮力矩 15.0/4.2/15.2 N·m；leg_step 0.28/1.0/0.49；wheel_step 0.03/4.99/0.87）+ 2 WARN（腿速/轮速/力矩冲击类）。**现有阈值不能复现这批 HARD** → 本表按"能复现 1217 3 HARD + 合理 WARN"标定（**初值**；原始固件表在部署同事处，拿到后以其为准并做 1217 遥测回放标定）；**连续 WARN 升级：同一项 2 次/1.0s 或 ≥3 次 WARN/2.0s → HARD**。
| 项 | WARN | HARD | 说明 / 1217 复现 |
|---|---|---|---|
| 腿速（单关节） | >7.0 rad/s 或 0.80×限幅 | **>9.0 rad/s** 或 0.95×限幅 | 1217 9.67/9.51 触 HARD；4.72 不触 → 若要 3 行都触发需 ≤4.7（过严，误停风险）建议先 9.0 并核对固件表 |
| 轮速（实测） | >10 rad/s（≈0.86 m/s 表面） | **>15 rad/s**（≈1.29 m/s） | 1217 24.37/15.97 触 HARD；7.14 仅 WARN；正常 cap 5.81 rad/s |
| 轮反转 | 反向 >0.5s | **反向 >1.5–2.0s 且（无进展/卡滞）** | 1217 短尝试即后轮倒转（1–3% 帧）→ 防误停；勿单用反转触发 HARD |
| 轮空转 | >0.7 m/s 持续>0.5s | **>1.5s 且 无进展** | 1217 ~10% 间歇 → 防误停 |
| 腿力矩（**LowState 实测 tau 或 PD 估计**；EFFORT：hip/thigh 60、calf 90、foot 15） | hip/thigh >30（0.50×）、calf >45（0.50×） | **hip/thigh >42（0.70×）、calf >63（0.70×）**（或统一 0.65×：39/39/58.5） | 1217 实测 tau 42.6/58.2/43.1 → 0.65×EFFORT 下均触 HARD（关节未知；hip/thigh 42、calf 58.5）；**用实测 tau 时注明**；PD 估计仅作后备 |
| 轮力矩（**实测 tau 或 PD 指令**） | >10 N·m（0.67×15） | **>14 N·m（0.93×15）** | 1217 15.0/15.2 触 HARD、4.2 不触；**注意 LowState 轮实测 tau 仅 ~7 N·m，FIELD 的 wheel_tau≈15 是 PD/上限量 → 阈值需按"实测"或"PD"分别标定（实测版阈值应更低，如 WARN 6/HARD 9，待 1217 回放确认）** |
| 电机温度（DDS m0–m15 temp；无逐电机电流） | >65–70°C | >80–85°C | 待固件表标定；`low_protection` 整机 motor_a 作后备（WARN/HARD 按固件） |
| leg_step（20ms Δdq） | >0.20 rad | **>0.28 rad** | 1217 0.28/1.0/0.49 均触 HARD（0.28 取 ≥） |
| wheel_step（20ms Δ轮速） | >2.0 rad/s | **>4.0 rad/s** | 1217 4.99 触 HARD；0.03/0.87 不触 |
| roll | >12°（持续0.3s）或 瞬时>15° | **>25°**（或瞬时>35°） | 1217 ±20° 未 HARD → 25 合理；WARN 12–15 |
| pitch | >25° | >40° 或 tilt>35° | — |
| 关节位置 | 软限位前 0.05 rad | 硬限位/奇异 | — |
| 卡滞/无进展 | <0.10m/1.0s | <0.15m/2.0s 或 2 次重试失败 | 1217 短尝试 5–6.5s 1.4–1.8m |
| 看门狗/通信 | >50ms 或 命令超时 | >100ms 或 急停 | — |
| 操作员 L1 | — | 松 L1/急停 | 立即停+退出 |
| 到顶 | 自适应证据（§4） | 到顶后 tilt/roll 超阈 | 安全停稳/退出（不参与抬腿） |
- **注意冲突（需 Lead/部署决定）**：训练策略腿速峰值 10–21 rad/s（个别 28），若 HARD 腿速 9.0 → 策略正常步态可能触发 HARD。**建议**：① 部署候选训练加腿速软罚/限幅（如 >8 rad/s 罚），使峰值 ≤8–9；或 ② HARD 腿速放宽到 18–20 并与 1217 原表核对；③ 先回放 1217 遥测 + sim 策略遥测标定。**保护动作只允许：限幅、降速、阻尼保持、停止/退出、到顶停稳**；禁止抬腿/相位/换步态。
- 保护记录：原始 net_out、滤波/限幅前后动作、保护事件（项/值/阈值/时间戳）、q/dq/轮速/电流/IMU、指令、阶段；回放可复现（同 ONNX+参数）。

## 7. 五阶段链 strategy 5 改造（部署同事/Lead 实施；B 配合）
1. **替换策略**：strategy 5 内 v449（L28/D6 + FSM 辅助 `alignFront/pivot/hold/resume`、`hit434/soft447`、任何相位抬腿/对齐）→ **纯 P3 策略**：§2 obs（6 帧、无 memory）→ ONNX → §3 解码 → 安全滤波/保护（§6）→ 电机。
2. **删除所有**规则抬腿/相位/交替/受阻→抬腿及 FSM 对抬腿的辅助；**保留**仅：EMA、轮 cap、Option A 软限位、tilt/保护停、到顶/卡住安全停、L1 退出；**五阶段链的阶段切换（5 阶段之间）也不得改抬腿**。
3. **状态机**：仅 IDLE/SETTLE → WALK（策略输出）→ STOP（到顶/卡住/保护/L1）→ HOLD/EXIT；WALK 中不改策略/不加规则；到顶检测只触发 STOP。
4. **模型加载**：`deploy.yaml`（§8）+ SHA256 校验；ONNX 输入 342、输出 16；无 memory/FSM 输入。
5. **单元测试（新增）**：① 同一 obs 序列：控制器输出 == ONNX + §3 解码（逐帧 ≤1e-5）；② 开/关 FSM 辅助（或删除前后）结果一致——证明 FSM 不参与抬腿；③ 无"规则抬腿"代码路径（grep/审查）；④ 保护单元测试（各阈值触发→动作；保护函数不看台阶几何）；⑤ L1/到顶/卡住/急停演练。
6. **diff/回滚**：记录 memory4→0、hip 0.125→0.25、wheel 5→10、wheels damping 1→2、FSM 删除、strategy 5 替换；保留 v449 配置与 SHA；一键切回；切换日志。
7. **核对**：S6/S12 wz 范围与训练 `stair_wz_cmd_*`（0.15–0.30）一致；`e_yaw` 裁剪 ±1.0（部署）；settle 50 步；obs noise=0。

## 8. P3 deploy.yaml 模板
```json
{
  "policy_id": "AS2W-P3-STAIR",
  "model_version": "<候选，如 P3-U7c-m100>",
  "model": "<对应 onnx>",
  "model_sha256": "<完整 SHA256>",
  "motion_gate": "CLOSED",
  "version_assertion": "manifest + SHA256 only, no embedded version",
  "step_dt": 0.02,
  "decimation": 4,
  "physics_dt": 0.005,
  "deterministic_action_delay": true,
  "observation_size": 342,
  "observation_size_u8": 486,
  "obs_mode": "base(57x6=342) | u8_proprio(81x6=486; frame[57:81]=slip4,blocked_dur4,tau_wheel4,lift_fk4,t_since_lift4,t_since_blocked4; see PROPRIO_OBS_SPEC.md)",
  "action_size": 16,
  "memory_size": 0,
  "history_frames": 6,
  "history_order": "latest_first",
  "obs_clip": 100.0,
  "obs_frame_layout": {"ang_vel": [0,3], "proj_gravity": [3,6], "command": [6,9], "dof_err": [9,25], "dof_vel": [25,41], "last_action": [41,57]},
  "obs_scales": {"ang_vel": 0.25, "proj_gravity": 1.0, "command": [2.0, 2.0, 0.25], "dof_err": 1.0, "dof_vel": 0.05, "last_action": 1.0},
  "obs_dof_err": "q - q_default (wheels: 0; POLICY_ORDER)",
  "obs_dof_vel": "dq*0.05 (POLICY_ORDER; wheels: measured rad/s)",
  "joint_names": ["FL_hip","FL_thigh","FL_calf","FR_hip","FR_thigh","FR_calf","RL_hip","RL_thigh","RL_calf","RR_hip","RR_thigh","RR_calf","FL_foot","FR_foot","RL_foot","RR_foot"],
  "lowstate_order": "type_major: [hip x4, thigh x4, calf x4, wheel x4] -> map to policy via spec §2.1",
  "default_joint_pos": [-0.15,0.6,-1.2, 0.15,0.6,-1.2, -0.15,0.6,-1.2, 0.15,0.6,-1.2, 0.0,0.0,0.0,0.0],
  "stiffness": [55,55,55,55,55,55,55,55,55,55,55,55, 0,0,0,0],
  "damping": [2,2,2,2,2,2,2,2,2,2,2,2, 2,2,2,2],
  "action_scale": [0.25,0.25,0.25,0.25,0.25,0.25,0.25,0.25,0.25,0.25,0.25,0.25, 10,10,10,10],
  "clip_actions": 100.0,
  "wheel_action_mode": "velocity_rad_s",
  "wheel_surface_cap_mps": 0.50,
  "wheel_vel_cap_rad_s": 5.814,
  "leg_action_ema_alpha": 0.60,
  "leg_action_ema_formula": "a = 0.60*a_raw + 0.40*a_prev (prev = last applied action, post soft-limit)",
  "pd": {"kp_leg": 55, "kd_leg": 2, "kp_wheel": 0, "kd_wheel": 2, "vel_scale": 10},
  "effort_limits_nm": {"hip": 60, "thigh": 60, "calf": 90, "foot": 15},
  "option_a_limits": {"front_swing_thigh": 1.20, "front_swing_calf_min": -2.65, "front_stance_thigh": 1.30, "front_stance_calf_min": -2.72, "rear_swing_thigh": 1.35, "rear_swing_calf_min": -2.85, "rear_stance_thigh": 1.40, "rear_stance_calf_min": -2.90},
  "swing_stance_proxy": "proprioceptive: wheel-bottom FK height > 2.5cm OR (low wheel torque/current & low velocity tracking error); no foot force sensor; no stair geometry; default stance; bench vs contact>5N",
  "command_mode": "stairs_legacy_2_2_0.25_eyaw",
  "heading_hold": {"enabled": true, "yaw_ref": "initial_stair_axis", "e_yaw_clip": 1.0, "note": "training 82% straight (wz=0) + 18% turn (wz=0.15-0.30); straight deploy wz=0 acceptable"},
  "vx_cmd_range_mps": [0.30, 0.38],
  "reset": {"pose": "default_joint_pos", "root_z_m": 0.456, "settle_steps": 50},
  "top_detection": {"mode": "safety_stop_only_adaptive", "pitch_flat_deg": 8, "flat_hold_s": 0.3, "min_time_s": 3.0, "no_fixed_N": true},
  "protection": {"table": "see REAL_ROBOT_INTERFACE_SPEC §6", "stop_limit_only": true, "no_lift_rules": true, "consecutive_warn_to_hard": "2/1.0s same item or >=3/2.0s"},
  "action_assists": {"jam_brake": 0.0, "wheel_brake": 0.0, "legmode": 0.0, "lift_mutex": 0.0, "lift_bonus": 0.0, "wheel_lift": 0.0, "ref_track": 0.0, "flight_practice": false},
  "simulation_tilt_deg": 35,
  "hardware_enabled": false
}
```
## 9. 干跑 / bench 计划（部署源码到位前先做；真机测试待授权）
0. **ENCOUNTER-LIFT bench（21:30 新口径）**：contact→lift 延迟（接触/face 首帧→抬 ≥2cm；中位 ≤0.1–0.2s）、face_push 帧/最长 run（≤2–3 帧）、越沿时 clear=wheel_bottom−upper_tread（≥4–5cm 达标率）、roll-up/drag（越沿底<upper−1cm / prelift<0）、每级每腿抬次（RL/RR 都抬、RL clear≥4–5）、空抬/early 率；**允许短暂触面**；first_kind 仅描述；复评 U8/U7b/U7d/U6a + 训练 U9/U9b；C `ENCOUNTER_LIFT_GATE` 与部署 bench 同口径。
0b. **U8 增量 bench**：24 维特征（`PROPRIO_OBS_SPEC.md`）sim↔C harness↔控制器逐维对齐（≤1e-5）；LowState DDS 序→POLICY 映射用 `low_capture_fast.log` 回放校验（q/dq/tau 逐电机）；tau PD 估计 vs 实测 tau 对比（腿/轮）；FK 静态标定（站立 h≈0）；obs 486 ONNX 导出/校验；`stair/deploy_patch/` Python 参考解码/obs 作为控制器实现的黄金参考。
1. **仿真一致性**：C `harness_mj` vs §3 解码参考（`contract.py`）同 ONNX×canonical/长宽随机：obs 逐维、EMA/cap/限位、last_action 闭环一致；**LowState 顺序映射 bench**（用 type-major 合成 LowState → POLICY obs → 与 sim 对比）；**raw 输出 min/max**（确认 clip ±100 足够）；**Option A 代理 vs contact>5N** 对比（动作差/clip 率/成功率）；**e_yaw ±1.0 vs ±0.6** 差异；**settle 50 vs 30**；**确定性延迟 ds=0 vs 训练随机延迟**。
2. **事件指标/自主性（C）**：`event_lift.py --ablate std|no_ema|no_cap|no_soft|raw` + `policy_autonomy`；U7/U7b/U7c 对比基线（A3c m75 空抬 31%、U6a m60 43%、U6c m40 29%、U6d m20 32%）；部署候选门槛见 §1。
3. **控制器 bench（台架/轮架空转）**：ONNX+obs+解码+保护；录制 obs 回放逐帧比对（≤1e-5）；推理 P99<10ms@50Hz；1000 步无 NaN/越界；保护表单元测试（含 1217 遥测回放：标定后应复现 3 HARD）；L1/到顶/卡住演练。
4. **低风险真机 dry-run（授权后）**：settle 1–2s → 平地 0.32 → 单级 12cm 低速 0.30 → 现场 8–9 级 0.32–0.35；操作员 L1 待命；**首轮不做规则/后处理兜底**；与 `REAL_ROBOT_ACCEPTANCE.md` 同口径；记录原始策略+消融双列。
5. **回滚**：保留 v449 配置/SHA；P3 异常一键切回。

---
**待办（B/Lead/C/部署）**：U7/U7b/U7c 收敛 + C 事件门 → 选部署候选 & 生成 deploy.yaml+SHA；若 342 obs 学不会 → 扩本体感觉特征（滑移/受阻/力矩估计/抬升估计/时间特征）并同步控制器；1217 遥测 + 固件保护表回放标定（尤其腿速 HARD 9→策略峰值冲突）；部署源码到位后出控制器补丁；真机测试待授权。

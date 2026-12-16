# AnyMotion 官方 mjlab 配置 vs FSM 本体配置 —— 差异与"应该采用什么配置"（2026-12-16）

> 结论先行：**保留"双合同隔离"**（当前实现）——同一个世界地图、同一个进程/查看器、同一个 MuJoCo 模型里放两套机器人；**AnyMotion 用官方 mjlab 机器人模型 + 官方环境/控制合同**，**FSM 本体技能（v449/空翻/起身/楼梯/特技）继续用其已验收的 FSM 合同**；播放时切换环境并隔离碰撞，播完恢复。
> 不要为了"统一"把 AnyMotion 改成 FSM 配置，也不要把 FSM 技能改成 mjlab 配置：实测（见 §4）两者交换配置后 strict 通过率未必立刻掉，但轨迹/落点/相位明显偏移、安全裕度大幅缩小，等于把已验收版本变成未验收版本。

证据目录：`eval/anymotion/config_experiments_20261216/`（4 组 AnyMotion 配置 × 104 clip 的逐条 CSV、`summary.json`、两个实验脚本）；P3：`venv mujoco` = mujoco 3.2.3 / onnxruntime 1.23.2 / numpy 2.5.5。

---

## 1. 机器人模型差异（`flat/as2w_scene.xml` 本机 vs `assets/anymotion/scene.xml` 官方）

| 项 | FSM 本体机器人（flat/as2w_scene.xml） | AnyMotion 官方机器人（assets/anymotion/scene.xml） |
|---|---|---|
| 总质量 | **26.000 kg**（base 10.58 + 4×[hip 0.75 + thigh 1.41 + calf 1.1 + foot 0.595]） | **26.000 kg**（base 10.08 + JT128 0.5 + 同样 4 腿；腿质量/惯量逐项一致） |
| 基座 | 10.58 kg、CoM (0.04571, −0.00070, 0.02044)、主惯量 0.18318/0.16502/0.04543（**已把 JT128 并进 base**） | base 10.08 kg + 刚性固连 `robot/JT128` 0.5 kg；合成 CoM (0.04648, −0.00070, 0.01971)、主惯量 0.18601/0.16785/0.04544 → 与本机差 **CoM 0.8 mm、惯量 ~2.8e-3（≈1.5%）** |
| 关节范围 | 相同（hip ±0.785、thigh −2..3.492 / 后腿 −1.3..4.19、calf −2.7677..−0.8133、轮无限制） | 相同 |
| 关节 armature | 无（hip/thigh/calf）；轮 0.02、damping 0.5（`Sim` 运行时把轮 damping 清零） | hip/thigh **0.026**、calf **0.038**；轮无 |
| 碰撞几何 | **18 个 STL 网格**（base+JT128+16 腿；mesh 凸包），`condim=3`，默认 friction (1, .005, .0001)，默认 solref (0.02,1)（FSM 下被 `Sim` 加硬到 0.007） | **31 个 primitive 碰撞体**（盒子/球/圆柱；`condim=6`、`solref=0.01`、默认 friction 同 1.0）+ 36 个视觉网格（contype=0） |
| 自碰撞 | **关闭**（`Sim` 碰撞掩码：link-link 不碰；轮-腿可碰）：link contype=2/aff=1\|4，wheel contype=4/aff=1\|2 | **开启**，靠 8 条 `<exclude>` 排除相邻（base–thigh ×4、thigh–foot ×4）；其余 link 间会碰 |
| 默认/初始姿态 | `STAND=[−0.15, 0.60, −1.20]*4`、轮 0、base z=0.45 | `default_q=[0, 0.9, −1.8, 0]*4`；`init_state` z=0.358659；各 clip 参考帧 0 的 root z 0.349–0.56 |
| 等效地面接触 | 摩擦 = max(机器人 1.0, 地面 0.62) = **1.0**；solref = avg(0.007, 0.007) = **0.007** | 摩擦 = max(机器人 1.0, 地面 1.0) = **1.0**；solref = avg(地形 0.02, 机器人碰撞体 0.01) = **0.015**（实测） |
| 自碰撞/接触求解 | 默认 MuJoCo 求解器：pyramidal + Newton，tolerance 1e-8 | 同（pyramidal + Newton，tolerance 1e-8） |

> 注：`Sim` 把**所有非官方机器人**的默认 solref (0.02,1) 改成 (0.007,1)（含地形与本机机器人网格）；AnyMotion 播放时恢复为 (0.02,1)，官方机器人碰撞体自身 0.01 → 接触 solref 0.015（与官方场景一致）。本机机器人此时站在 0.02 接触上（仍稳定，upright_min ≈0.99–1.00）。播完恢复 0.007。
> 注：摩擦按 MuJoCo 规则是两 geom 的 **逐元素 max**，所以原始地面 0.62 对本机/官方机器人都不生效（都=1.0）；只有沙地 1.1 会比 1.0 高、泥地 0.42 会被机器人 1.0 盖掉。AnyMotion 播放时把地面设 1.0 是"显式对齐官方地形值"，今天是 no-op，但避免以后机器人 geom 摩擦改小后合同漂移。

## 2. 控制合同差异

| 项 | FSM 本体（v449 / FSM 技能） | AnyMotion 官方 |
|---|---|---|
| 执行器 | `<motor>` **力矩**；FSM 软件 PD：v449 kp55/kd2（腿）、轮 kd1；FACTORY_STAND/GETUP kp200/kd4；力矩裁剪 ±60/60/90/15；超速方向切力矩（25/25/16.67/98.47 rad/s） | `<general>` **affine 位置 PD** 写在 XML：hip/thigh kp=102.644 kd=6.53451；calf kp=150.018 kd=9.55044；轮 kp0/kd0.5（速度伺服，ctrl=目标轮速）；forcerange ±60/60/90/15；**PMSM 包络每 5 ms 子步**在 Python 里裁剪（knee 0.70、w_max 25/25/16.67/98.47） |
| 策略/观测 | flat 策略 v449：obs 342 → action 16（腿位置/轮速）；50 Hz；技能为手写脚本/参考轨迹 | `policy.onnx`（30 MB）：`obs_hist[1,10,60] + goal[1,470]` → action 16；默认 q0/alpha；50 Hz = 4×5 ms；每 clip 从参考帧 0 重置；终止 height 0.095 m / tilt 0.8 / ori 0.6 rad；strict：`tracked_to_end` + `|drot|<30°` + `ori_end<30°` + `z_max<0.0874 m` + `xy_end<0.35 m` |
| 站姿 | STAND（内八微蹲，z 0.45） | Q/H/F 姿态序列（四足蹲伏/后腿站立/前腿倒立），z 0.349–0.56 |
| 状态机 | FSM 技能混合/空翻队列/楼梯对正/倾倒保护 | 固定 clip 回放（播完保持 1.0 s 再交回） |

## 3. 环境 / 求解器差异

| 项 | FSM 本体环境 | AnyMotion 官方环境 |
|---|---|---|
| timestep | **0.00125 s**（50 Hz = 16 子步） | **0.005 s**（50 Hz = 4 子步） |
| 积分器 | **Euler**（MuJoCo 默认） | **implicitfast** |
| 迭代 | iterations 100 / ls_iterations 50（默认） | iterations 10 / ls_iterations 20（官方 scene 另有 ccd_iterations 50；3.2.3 副本去掉） |
| tolerance / cone / solver | 1e-8 / pyramidal / Newton | 1e-8 / pyramidal / Newton |
| 接触 solref（机器人-地面） | 0.007（`Sim` 加硬后） | 0.015（=avg(地形 0.02, 机器人 0.01)） |
| 接触摩擦 μ | 1.0（max 规则） | 1.0 |
| 世界 | 14×12 m 实验室地图（楼梯/沙泥/碎石/圆锥/障碍/墙） | 无限空地平面 |
| 世界共享 | 组合模型 `flat/as2w_scene_any.xml` = 本机地图 + 官方 `robot/*` 机器人；官方机器人在空地 (6,−8)（候选 6 处避开本体机器人）播放，平时停 (40,0) 且关闭碰撞（不参与解算器） | — |

## 4. 实测："采用哪种配置才合理"

### 4.1 AnyMotion 104 clip 在 4 种环境配置下（同一官方机器人模型、同一组合地图、同一策略/PMSM）

脚本：`eval/anymotion/config_experiments_20261216/exp_anymotion_configs.py`（每 clip 参考帧 0 重置、`--hold` 等合同不变；本机机器人站立在旁；按 5 ms/1.25 ms 子步施加 PMSM 裁剪）。

| 变体 | 选项 | 接触 | full | strict | 与官方通过/失败一致 | 最大偏差 vs 独立官方场景（drot / ori_end / z_max / xy_end） |
|---|---|---|---|---|---|---|
| **A 官方配置（采用）** | 5 ms implicitfast / 10 / 20 | 地形 0.02（接触 0.015）、µ 1.0 | 104/104 | **104/104** | 104/104 | **0.007° / 0.01° / 0.3 mm / 3.6 mm** |
| B 官方选项 + FSM 接触 | 5 ms implicitfast / 10 / 20 | 地形 0.007（接触 0.0085）、µ 0.62 | 104/104 | 104/104 | 104/104 | 5.26° / 1.29° / 21.5 mm / 83.9 mm |
| C FSM 选项 + 官方接触 | 1.25 ms Euler / 100 / 50 | 地形 0.02（接触 0.015）、µ 1.0 | 104/104 | 104/104 | 104/104 | 15.52° / 0.39° / 37.2 mm / 58.0 mm |
| D FSM 全配置 | 1.25 ms Euler / 100 / 50 | 地形 0.007、µ 0.62 | 104/104 | 104/104 | 104/104 | 16.35° / 0.94° / 41.5 mm / 118.3 mm |

- strict 阈值：drot<30°、z_max<87.4 mm、xy_end<350 mm。D 下最差 `F2Q_back450_twist180_approx` drot 偏 16.35°、`H2H_back720` xy 偏 118 mm、`F2F_back720` z 偏 41.5 mm、ori 偏 0.94°；`drot>10°` 1 条、`xy>5 cm` 6 条、`z>4 cm` 2 条（A 全部为 0）。
- 结论：**strict 通过率对配置不敏感（都 104/104），但"还是不是官方那套动作"很敏感**——FSM 配置下 104 个里有的偏 16°、11.8 cm，裕度从"几乎零偏差"缩到约 1/2～1/3；并且这些偏差意味着与官方 `strict` 指标不再可直接对照。要保留"104/104 官方 strict、逐条指标可复现"的验收证据，AnyMotion 必须用 **官方配置（A）**。

### 4.2 FSM 技能在 FSM 环境 vs mjlab 环境（同一本机机器人模型；只改选项+接触）

脚本：`eval/anymotion/config_experiments_20261216/exp_fsm_official_env.py`（mjlab 环境 = 5 ms implicitfast / 10 / 20、µ 1.0、solref 0.02；FSM 环境 = 1.25 ms Euler / 100 / 50、µ 0.62、solref 0.007）。

| 场景 | FSM 环境（已验证） | mjlab 环境 |
|---|---|---|
| 平地直行 2.0 s (vx 1.0) | FLATWALK，x=1.377，upright_min 0.995 | FLATWALK，x=1.338，upright_min 0.996（可用，位移差 4 cm） |
| 后空翻 | 结束 FACTORY_STAND，x=5.888，upright 1.0 | 结束 FACTORY_STAND，**x=5.314（落点差 0.57 m）**，upright 0.998 |
| 侧空翻（3.6 s 窗口） | 结束 FACTORY_STAND | **仍处于 SIDEFLIP**（相位/时长变了；upright 0.998，需更长等待） |
| 实验室楼梯 11 s | 上顶 FLATWALK，x=8.352、y=−3.139，upright_min 0.925 | 上顶 FLATWALK，x=8.393、**y=−2.606（横向偏 0.53 m，已到走廊边缘）**，upright_min 0.918 |

- 结论：FSM 技能在 mjlab 环境**未必马上失败，但行为已变**（空翻落点、侧空翻相位、楼梯横向位置）→ 换成 mjlab 配置等于让所有已验收版本变成未验收版本；需要重跑空翻/楼梯/入口门控/`test_flip_chain`/`test_stair_assist` 并可能重调 tape/门控。**不建议**。
- 另外本机机器人模型与官方机器人模型本身也不同（mesh+condim3 vs primitive+condim6、armature、自碰撞策略、base 拆分）；若把 FSM 技能切到官方机器人模型，等于换机器人模型 → 按训练纪律属于**新版本**，需重新验收 v449/起身/空翻/楼梯（并可能重训），远超"AnyMotion 并入"所需。

### 4.3 为什么不是"全局统一成官方 mjlab 配置"

- 对 AnyMotion：统一成 mjlab 配置有收益（指标可对照、裕度大）；但 FSM 技能会退化/需重验（§4.2）。
- 对 FSM：统一成官方机器人模型 + 官方环境 = 新机器人合同，须重训/重验 v449、getup、flip tapes、stair gates；当前没有证据表明会更好（本机模型是与 v449 一起验证的；官方模型虽有更规范 primitive 碰撞/armature，但会改变闭环）。
- 因此合理配置 = **同一世界/同一查看器/同一进程 + 两套已验证合同隔离**：
  - 播放 AnyMotion：官方 `robot/*` 模型 + 官方选项 (5 ms implicitfast/10/20/tol 1e-8) + 地形 solref 0.02（接触 0.015）+ 地面 µ 1.0（显式对齐）+ 官方 PD/PMSM；本机机器人保持 FACTORY_STAND（kp200/kd4，接触 0.02，upright_min≈0.99–1.00）；官方机器人碰撞开启、自碰撞按官方 8 excludes。
  - 其他时间：本机机器人 + FSM 选项 (1.25 ms Euler/100/50) + solref 0.007 + 接触/碰撞按 `Sim`（自碰撞关闭、link/轮/地形掩码）；官方机器人停 (40,0)、碰撞关闭、不进解算器 → 本机技能与单机器人地图等价（空翻/平地 max|dpos| 1e-14–1e-8）。
  - 唯一"共享"的是世界几何、查看器、进程、时钟与相机；机器人/控制/环境按策略隔离。

## 5. 采用的最终配置（已实现）

| | FSM 技能（默认） | AnyMotion 播放时 |
|---|---|---|
| 机器人模型 | 本机 `base_link` + 4 腿（mesh 碰撞、condim3、无 armature） | 官方 `robot/*`（primitive 碰撞、condim6、armature、8 excludes） |
| 本机机器人 | 正常控制 | 站立在旁：kp200/kd4，接触 solref 0.02，upright_min≈0.99–1.00 |
| 官方机器人 | 停 (40,0)、碰撞关闭、不参与解算器 | 参考帧 0 → 空地 (6,−8)（避开本机机器人 ≥2.2 m 的候选空地）；官方 PD + 每 5 ms PMSM 裁剪；之后 `--hold 1.0` |
| MuJoCo 选项 | dt 0.00125、Euler、iters 100、ls 50、tol 1e-8 | dt 0.005、implicitfast、iters 10、ls 20、tol 1e-8 |
| 接触 solref | 0.007（地形+本机） | 0.02（地形+本机）；官方-地面接触 0.015 |
| 摩擦 | 有效 1.0（max 规则） | 有效 1.0（地面显式设 1.0） |
| 相机 | 跟随本机机器人 | 跟随官方机器人 |
| 结束 | — | 恢复选项/接触/摩擦、官方机器人停 (40,0) 且关闭碰撞、相机回本机机器人、FSM 留在 FACTORY_STAND |

验证（P3）：
- 官方场景（`scene_323.xml`，3.2.3）：104/104 strict；与 `official_skills.csv` 104/104 一致（3.11 结果相同）。
- 重组（A）：104/104 strict，与独立官方场景 104/104 一致，最大差 0.007°/0.01°/0.3 mm/3.6 mm。
- FSM 本体世界单会话 104 clip：104/104 strict，与独立场景 104/104 一致，最大差 drot 0.0017°、ori_end 0.0046°、xy_end 0.3 mm；本机机器人 upright 1.0、z=0.4484；37 s。见 `eval/anymotion/inworld_rerun.csv`。
- 模型等价（`tests/test_anymotion_world.py`）：平地走 max|dpos| ≤1e-5（典型 1e-8）、后空翻 1e-14；状态逐帧一致。
- 按键/手柄/队列/循环/切换/打断：`test_mimic_combo`、`test_anymotion_world`、PTY 键盘 E2E、虚拟 DualSense E2E、`test_flip_chain`、`test_stair_assist`（旧地图+组合地图）全过。

## 6. 复跑

```bash
# AnyMotion 4 种配置（P3；约 5 分钟；输出 /tmp/exp_anymotion_cfg/）
python eval/anymotion/config_experiments_20261216/exp_anymotion_configs.py
# FSM 技能在两种环境（约 1 分钟）
python eval/anymotion/config_experiments_20261216/exp_fsm_official_env.py
```
（脚本里 `FSM_ROOT=/home/robot/as2w_fsm`；重跑前确认 `flat/as2w_scene_any.xml`、`assets/anymotion/*`、`/tmp/any323.csv`（独立官方场景 104 复跑 CSV）存在。）

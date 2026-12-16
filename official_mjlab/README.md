# 官方 mjlab 配置与资产包（AnyMotion as2w，2026-12-16）

> **用途**：把“全局统一成官方 mjlab 配置”所需的**官方机器人模型 / 环境 / 控制合同 / 策略与参考资产**冻结成一个可校验、可复现的基线包；在迁移改动之前先打包留档。
> **状态**：**打包与文档已完成；全局统一迁移尚未开始**（按"做之前先打包总结"的要求）。迁移方案见 [`docs/global-unify-mjlab-plan-20261216.md`](../docs/global-unify-mjlab-plan-20261216.md)。
> 当前线上 FSM 仍是**双合同基线**（`as2w-fsm` commit `fe16cae`）：FSM 本机 Y23 机器人 + FSM 环境；AnyMotion 用官方 `robot/*` 机器人 + 官方环境，在世界地图内同一查看器播放。
> 全部为 **MuJoCo 仿真**；未连接真机、未下发 LowCmd；仿真通过 ≠ 实机保证。

---

## 0. 一句话配置（官方 mjlab as2w）

官方 AnyMotion **as2w**（v0.1.0，commit `5c5a24ddf89998cc13be3d249146c6f9efbb98b3`）：

- **机器人**：26.000 kg 轮足机器人（base 10.08 kg + 刚性固连 `robot/JT128` 0.5 kg + 4×[hip 0.75 + thigh 1.41 + calf 1.1 + foot 0.595]）；16 个关节（FL/FR/RL/RR × hip/thigh/calf/foot）+ 自由根 `robot/root`；**31 个 primitive 碰撞体**（盒/球/柱，`condim=6`、`solref=0.01`）+ 36 个视觉网格；**自碰撞开启**，靠 8 条 `<exclude>` 排除相邻；hip/thigh armature 0.026、calf 0.038；默认 `default_q=[0,0.9,-1.8,0]*4`。
- **控制**：16 个 `<general>` **affine 执行器**（不是力矩电机）：腿 = 位置 PD，**hip/thigh kp=102.644 kd=6.53451、calf kp=150.018 kd=9.55044**，torque ±60/60/90；轮 = 速度伺服 **kp=0 kd=0.5**，torque ±15；**每 5 ms 子步做 PMSM 包络裁剪**（`motor_knee=0.70`，`tau_max` 60/60/90/15，`w_max` 25/25/16.67/98.47 rad/s）。
- **环境**：`timestep=0.005`、`integrator=implicitfast`、`iterations=10`、`ls_iterations=20`、`tolerance=1e-8`、`cone=pyramidal`、`solver=newton`（官方场景另有 `ccd_iterations=50`）；地形平面摩擦 1.0、solref 0.02；**机器人-地面有效接触**：`dim=6`、摩擦 `[1.0, 1.0, 0.005, 0.0001, 0.0001]`、**solref = avg(0.02, 0.01) = 0.015**、solimp `[0.9,0.95,0.001,0.5,2.0]`（实测，见 §2.3）。
- **策略/合同**：`policy.onnx`（31 MB，opset 17）`obs_hist[1,10,60] + goal[1,470] → action[1,16]`；50 Hz 控制 = 4×5 ms；每个 clip 从参考帧 0 重置；终止 height 0.095 m / tilt 0.8 / ori 0.6 rad；**strict**：`|drot|<30°`、`ori_end<30°`、`z_max<0.0874 m`、`xy_end<0.35 m`、`tracked_to_end`；播完 `--hold 1.0 s`。104 条参考（pitch 35 / twist 18 / roll 18 / jump 27 / transition 6），官方 CPU 评估 104/104。

---

## 1. 包内容

### 1.1 归档

| 文件 | 说明 |
|---|---|
| `dist/as2w-official-mjlab-20261216.tar.gz` | **自包含归档**：解压后根目录 `as2w-official-mjlab-20261216/`，内部路径与仓库一致（`flat/meshes`、`assets/anymotion/...` 相对引用可直接用），含 `SHA256SUMS`（覆盖全部文件） |
| `dist/as2w-official-mjlab-20261216.tar.gz.sha256` | 归档 SHA-256（`<hash>  <filename>`） |
| `official_mjlab/` | 包元数据（本 README、`official_mjlab.json`、`robot_as2w_official.xml`、`provenance.json`、`SHA256SUMS`） |

归档只镜像仓库已有路径，**不新增重复资产**；仓库内同源文件可直接使用。

### 1.2 仓库内文件清单

| 路径 | 内容 |
|---|---|
| `official_mjlab/README.md` | 本总结文档（归档根 `README.md` 同内容） |
| `official_mjlab/official_mjlab.json` | **机器可读配置快照**：机器人（bodies/joints/armature/碰撞体/自碰撞 excludes）、环境/接触、执行器与 PMSM、观测/动作/终止/strict 合同、策略与参考哈希清单、世界与空地、双合同基线、统一目标与迁移要求（约 74 KB） |
| `official_mjlab/robot_as2w_official.xml` | **官方机器人独立 MJCF**：`robot/*` 子树 + 官方选项/执行器/8 条 excludes/keyframe，无地形；`meshdir=../flat/meshes`；为兼容 mujoco 3.2.3 去掉 `ccd_iterations` 与 light `type="directional"`；已与 `scene_323.xml` 机器人参数逐项比对一致 |
| `official_mjlab/provenance.json` | 来源、哈希、验证记录、P3 环境 |
| `official_mjlab/SHA256SUMS` | 139 条关键资产哈希（repo-relative；仓库根或归档根执行 `sha256sum -c official_mjlab/SHA256SUMS` 均可） |
| `assets/anymotion/` | `policy.onnx`（30 MB）、`reference/*.bin`（104 条，515 float32/帧）、`policy_spec.json`、`clips.json`、`golden.json`、`cpu_eval.json`、`scene.xml`（官方场景；仅 `meshdir` 改为 `../../flat/meshes`）、`scene_323.xml`（3.2.3 兼容副本）、`README.md` |
| `flat/` | `as2w_scene.xml`（14×12 m 统一世界地图 + 旧 Y23 机器人；回退用）、`as2w_scene_any.xml`（世界 + 旧 Y23 + 官方机器人；双合同基线默认模型）、`make_world.py`、`make_any_scene.py`、`src/`（地形生成源）、`meshes/*.STL`（18 个，官方/本体共用；与官方 Release 逐字节一致） |
| `tools/` | `anymotion_core.py`（合同/指标 + 官方机器人玩家，FSM 与 runner 共用）、`anymotion_run.py`（独立官方场景 104 批量复验/对照）、`pack_official_mjlab.py`（本包生成脚本） |
| `eval/anymotion/` | `official_skills.csv`、`official_*_cpu_eval.json`、`xml_scene_rerun.csv`、`inworld_rerun.csv`/`.log`、`config_experiments_20261216/`、`README.md`、`repro-20261216-README.md` |
| `docs/` | `anymotion-inworld-config-20261216.md`（配置差异与"为什么双合同"实验）、`global-unify-mjlab-plan-20261216.md`（全局统一迁移方案） |

> 本包**不含** FSM 代码与策略权重（`as2w_fsm.py` + `policies/` 约 110 MB 在完整仓库里）；FSM 基线为 `as2w-fsm` commit `fe16cae`。包只冻结"官方 mjlab 那一侧"的配置与资产，供迁移与回退对照。

---

## 2. 官方配置快照（对应 `official_mjlab.json`）

### 2.1 机器人（`robot`）

| 项 | 值 |
|---|---|
| 模型 | 官方 mjlab AS2-W；名称前缀 `robot/*`；根 `robot/base_link` + 自由关节 `robot/root` |
| 维度 | `nq=23`、`nv=22`、`nu=16`、`nbody=19`（含 world）、`njnt=17`、`ngeom=67`、`nmesh=18` |
| 总质量 | **26.000 kg**（base 10.08 + JT128 0.5 + 4×hip 0.75 + 4×thigh 1.41 + 4×calf 1.1 + 4×foot 0.595） |
| 关节范围 | hip ±0.785；thigh −2.0..3.492（后腿 −1.3..4.19）；calf −2.7677..−0.8133；foot 连续旋转 |
| armature | hip 0.026、thigh 0.026、calf 0.038；轮 0 |
| 碰撞体 | **31 个 primitive**（base：box + sphere + cylinder；thigh/calf：cylinder/box；foot：cylinder r=0.0859272、半宽 0.0259075）；`condim=6`、`solref=(0.01,1)`、默认摩擦 (1, .005, .0001)、contype=1/conaffinity=1 |
| 视觉 | 36 个 mesh geom（contype=0/conaffinity=0） |
| 自碰撞 | **开**；8 条 `<exclude>`：base–{FL,FR,RL,RR}_thigh、{FL,FR,RL,RR}_thigh–foot |
| 默认/初值 | `default_q=[0,0.9,-1.8,0]*4`；keyframe `init_state` qpos z=0.358659；参考帧 0 的 root z 随 clip 0.349–0.56 |

### 2.2 执行器 / 控制（`control`）

| 执行器 | 角色 | gainprm | biasprm | 等效 kp / kd | forcerange |
|---|---|---|---|---|---|
| `robot/FL_hip_joint`（×4 hip） | 腿位置 PD | 102.644 | `0 -102.644 -6.53451` | kp **102.644** / kd **6.53451** | ±60 Nm |
| `robot/FL_thigh_joint`（×4 thigh） | 腿位置 PD | 102.644 | 同上 | kp **102.644** / kd **6.53451** | ±60 Nm |
| `robot/FL_calf_joint`（×4 calf） | 腿位置 PD | 150.018 | `0 -150.018 -9.55044` | kp **150.018** / kd **9.55044** | ±90 Nm |
| `robot/FL_foot_joint`（×4 wheel） | 轮速度伺服 | 0.5 | `0 0 -0.5` | kp 0 / kd **0.5** | ±15 Nm |

- 腿：`ctrl` = 位置目标；轮：`ctrl` = 速度目标；`ctrllimited=false`（XML 的 ctrlrange 只是参考，不裁剪；裁剪由策略动作范围 + PMSM 包络完成）。
- **PMSM 包络裁剪**（每 5 ms 子步）：`k_m=1−knee`，`w_r=qd/w_max`，`tau_lo/hi=tau_max·clip((±1−w_r)/k_m,−1,1)`，`u_lo/hi = q+(tau+kd·qd)/kp`（腿）或 `qd+tau/kd`（轮），`ctrl=clip(u_des,u_lo,u_hi)`；`knee=0.70`，`tau_max=[60,60,90,15]`，`w_max=[25,25,16.67,98.47]`。参考实现：`tools/anymotion_core.py::_pmsm_clip_ctrl`。
- 动作：`16 = 12 腿位置 + 4 轮速度`；腿 `q0 + alpha·a`，轮 `clip(alpha·a, ±98.47)`；`alpha`、`q0` 见 `official_mjlab.json → control.action`。
- 50 Hz 控制（`control_dt=0.02`）= 4 × 5 ms 物理子步。

### 2.3 环境与接触（`environment`）

| 项 | 值 |
|---|---|
| 选项 | `timestep 0.005`、`integrator implicitfast`、`iterations 10`、`ls_iterations 20`、`tolerance 1e-8`、`cone pyramidal`、`solver newton`、`gravity (0,0,-9.81)`；官方场景 `ccd_iterations 50`（机器人只有 primitive 碰撞，ccd 不影响它；`robot_as2w_official.xml`/`scene_323.xml` 省略以兼容 3.2.3） |
| 地形 | 平面 `terrain`：摩擦 (1.0, .005, .0001)、默认 solref (0.02, 1.0)、默认 solimp (0.9, .95, .001, .5, 2.0)、condim 3 |
| 机器人-地面有效接触（实测） | `dim=6`、摩擦 `[1.0, 1.0, 0.005, 0.0001, 0.0001]`、**solref `[0.015, 1.0]`**、solimp `[0.9, 0.95, 0.001, 0.5, 2.0]` |
| 组合规则 | 摩擦 = 两 geom **逐元素 max** → max(1.0, 1.0) = 1.0；solref = 按 solmix（默认 1）**加权平均** → avg(0.02, 0.01) = **0.015**；condim = max(3, 6) = 6 |

> 对比：FSM 本机环境的有效接触是 `solref 0.007`（地形+本机网格被 `Sim` 加硬）与 `0.00125 s Euler`；这是双合同基线里 AnyMotion 播放时必须临时切换的原因。详见 `docs/anymotion-inworld-config-20261216.md` 与 `eval/anymotion/config_experiments_20261216/`。

### 2.4 策略/合同（`contract`）

| 项 | 值 |
|---|---|
| 观测 | 60 维 × 历史 10 帧 = `obs_hist[1,10,60]`：`q−q0(16) | dq(16) | base_ang_vel_b(3) | −R[2,:](3) | a_prev(16) | (R_ref^T R)[:, :2].reshape(6)`；`goal[1,470]`（10 帧） |
| 动作 | `action[1,16]`；腿位置目标 / 轮速度目标（见 §2.2） |
| 重置 | 官方机器人置到参考帧 0（root pos/quat/vel + 关节 q/qd），`qacc_warmstart` 清零 |
| 终止 | 高度偏差 > 0.095 m、tilt > 0.8、ori > 0.6 rad |
| strict | `|drot|<30°`、`ori_end<30°`、`z_max<0.0874 m`（= min(0.10, 0.25·0.3495)）、`xy_end<0.35 m`、`tracked_to_end`（`T≥L−1` 且未失败） |
| 播完 | `hold 1.0 s` 后交回 FSM / 下一 clip |
| 参考实现 | `tools/anymotion_core.py::clip_metrics/pmsm_audit`；与官方 `eval.py` 口径一致 |

### 2.5 策略 / 参考 / 世界

| 项 | 值 |
|---|---|
| 策略 | `assets/anymotion/policy.onnx`，SHA-256 `6dd593acf9028d9e390d266f5d801d7cc5ccddc3a5dd65d886efa930fe4390a5`；官方 `best.pt`（不随包发布）SHA-256 `54b1a48d4c0f4cfd089890fe2c9403bfd0ee779cfdb29e308d4782b9d64f09e1` |
| 参考 | `assets/anymotion/reference/*.bin` 104 条；每条 515 float32/帧：goal 470 + root pos 3 + quat 4 + v 3 + w 3 + q 16 + qd 16；家族 pitch 35 / twist 18 / roll 18 / jump 27 / transition 6；104 个 SHA-256 在 `official_mjlab.json → references.sha256` |
| 世界 | **保留我们的 14×12 m 地图**（`flat/as2w_scene.xml`）：实验室 4 级楼梯 17/15/15/13 cm + 平台 + 3 m 坡道、B/C 楼梯、旧石阶+坡道、碎石路、4 圆锥、沙/泥/水、障碍带、边界墙 |
| AnyMotion 空地 | 默认 (6, −8)；候选 `[(6,−8),(4.6,−7.2),(6.6,−5.8),(3.6,−8.8),(7.2,−9.0),(−6.6,−8.4)]`（避开本体机器人 ≥2.2 m）；官方机器人平时停 (40, 0)（双合同基线） |

---

## 3. 校验与复现

### 3.1 关键哈希（完整清单见 `official_mjlab/SHA256SUMS` / `official_mjlab.json`）

| 文件 | SHA-256（前 16 位；完整值见清单） |
|---|---|
| `assets/anymotion/policy.onnx` | `6dd593acf9028d9e…` |
| `assets/anymotion/scene.xml` | `930693b73b717ea8…` |
| `assets/anymotion/scene_323.xml` | `42e2d03745ba6b50…` |
| `assets/anymotion/policy_spec.json` | `2f0af8bdb92d1cbb…` |
| `assets/anymotion/clips.json` | `340e95af9851215f…` |
| `official_mjlab/robot_as2w_official.xml` | `ed68b63fde7e9091…` |
| `flat/as2w_scene.xml`（世界地图） | `91bd4d59df8901e8…` |
| `flat/as2w_scene_any.xml`（双合同基线模型） | `fb79579d26f6f79f…` |
| `tools/anymotion_core.py` | `bfa01bacb8a0cc0c…` |
| 归档 `dist/as2w-official-mjlab-20261216.tar.gz` | 见 `dist/as2w-official-mjlab-20261216.tar.gz.sha256` |

### 3.2 校验

```bash
# 归档：解压后校验全部文件
tar -xzf dist/as2w-official-mjlab-20261216.tar.gz
cd as2w-official-mjlab-20261216 && sha256sum -c SHA256SUMS
# 仓库内校验关键资产（在 as2w_fsm 根目录）
sha256sum -c official_mjlab/SHA256SUMS
```

### 3.3 复现

```bash
# 重新生成 robot XML / config JSON / provenance / SHA256SUMS / 归档（确定性 gzip，mtime=0）
python tools/pack_official_mjlab.py            # 加 --no-archive 只生成元数据
# 官方场景 104 clip 复验（P3：mujoco 3.2.3 + ORT 1.23.2；默认自动回退 scene_323）
/home/robot/venvs/mujoco/bin/python tools/anymotion_run.py --all --headless \
    --out /tmp/any323.csv --compare eval/anymotion/official_skills.csv
# （mujoco≥3.11 环境下用 scene.xml，同样 104/104）
```

### 3.4 已完成的包级验证（2026-12-16，P3）

- `robot_as2w_official.xml` 在 venv mujoco 3.2.3 可加载：`nq=23 / nv=22 / nu=16 / nbody=19 / ngeom=67 / nmesh=18 / njnt=17`、`dt 0.005 / implicitfast / iters 10 / ls 20 / tol 1e-8 / pyramidal / newton`、总质量 26.0、excludes 8；与 `scene_323.xml` 的机器人 body/inertia/关节范围/执行器 gain-bias-forcerange/碰撞体参数**逐项一致**。
- `official_mjlab/SHA256SUMS`：139 条全部匹配（本地复核 0 missing / 0 mismatch）。
- 官方场景复验、本体世界复验、配置实验数据见 §5 与 `eval/anymotion/`。

---

## 4. 来源、边界与声明

- **AnyMotion**：tag v0.1.0，commit `5c5a24ddf89998cc13be3d249146c6f9efbb98b3`；本包使用其 Release 的 as2w 资产（`web/policy.onnx`、104 条参考、`policy_spec.json`、`scene.xml`/`scene.mjb`、`best.pt`）。**不包含也不分发其源码**；运行时合同由 Release 资产重写（`tools/anymotion_core.py`）并与官方 CPU 评估（`eval/anymotion/official_*.json`）对拍。**再分发/使用官方资产请遵守 AnyMotion 上游许可**；本包仅用于本项目仿真验收。
- **`scene.xml` 改动**：仅 `meshdir` → `../../flat/meshes`（18 个 STL 与官方 Release `assets/` 逐字节一致）。`scene_323.xml` 仅去掉 3.2.3 不支持的 texture `colorspace`、light `type`、option `ccd_iterations`，语义等价（3.2.3 复跑 104/104 strict）。
- **我们的世界/工具/旧机器人**：`flat/` 世界地图、`tools/`、`eval/` 来自 `as2w-fsm` 仓库（基线 commit `fe16cae`）。
- **已知限制**：XML 场景与官方 `scene.mjb` 有毫米/小角度级差异（早期复现：drot 中位 0.04°/最大 2.95°，z_max 中位 2 mm/最大 19 mm，PMSM 包络中位 0.003/最大 0.083）；官方 `golden.json` 含 self-collision 审计（如 Q2Q_jump `max_self_pen_mm=0.0`），本仓库 runner 未做 self-collision 审计与 GPU strict；复现结论均为 CPU；**仿真通过 ≠ 实机**；未做真机/CPRO 部署与 C++ 对拍。

---

## 5. 验证快照（2026-12-16，P3）

| 项 | 结果 |
|---|---|
| 官方场景 3.2.3（`scene_323.xml`） | **104/104** tracked_to_end & strict；与 `official_skills.csv` 通过/失败 **104/104 一致**（3.11 下同） |
| 本体世界单会话 104 clip（`inworld_rerun.csv`） | **104/104** full+strict；与独立场景 **104/104 一致**；最大差 drot 0.0017°、ori_end 0.0046°、xy_end 0.3 mm；本机机器人 upright 1.0、z=0.4484；37 s（headless） |
| 组合模型（官方配置 + 本机机器人站立在旁） | **104/104** full+strict；与独立场景 104/104 一致；最大差 drot 0.007°、ori_end 0.01°、z 0.3 mm、xy 3.6 mm；本机机器人 upright_min 0.9922 |
| 配置实验 A–D（`config_experiments_20261216/`） | A 官方：104/104，差 ≤0.007°/3.6 mm；B 官方选项+FSM 接触：104/104，差 5.26°/83.9 mm；C FSM 选项+官方接触：104/104，差 15.52°/58.0 mm；D FSM 全配置：104/104，差 16.35°/118.3 mm → 采用官方配置（双合同隔离时） |
| 本机技能在 mjlab 环境 | 平地走 OK；后空翻落点差 0.57 m；侧空翻 3.6 s 仍未回站定；楼梯横向漂 0.53 m → 基线不统一（`exp_fsm_official_env.py`） |
| FSM 回归（基线 `fe16cae`） | `test_mimic_combo`、`test_anymotion_world`、`test_gamepad_unit`、`test_v398_unit`、`test_flip_chain`（旧/组合地图）、`test_stair_assist`（旧/组合地图）、PTY 键盘 E2E、虚拟 DualSense E2E 全过 |
| 线上状态 | P3 `/home/robot/as2w_fsm` 与本仓库基线一致；GUI 运行中（PID 2571425，自动识别实体 DualSense，`gui.log` 无报错） |

---

## 6. 当前基线 vs 全局统一目标

| 项 | 当前（`fe16cae` 双合同） | 全局统一目标（官方 mjlab 配置） |
|---|---|---|
| 机器人 | FSM 用本机 Y23（mesh 碰撞、condim3、无 armature、自碰撞关）；AnyMotion 用官方 `robot/*` | **只用官方 `robot/*`**（primitive 碰撞 condim6、armature、8 excludes、自碰撞开、base+JT128） |
| 环境 | FSM：1.25 ms Euler/100/50；AnyMotion：5 ms implicitfast/10/20 | **全部** 5 ms implicitfast/10/20/tol 1e-8 |
| 接触 | FSM：solref 0.007；AnyMotion：0.02（接触 0.015） | **全部** 官方：solref 0.02（接触 0.015）、µ 1.0、condim 6 |
| 控制 | FSM：力矩电机 + 软件 PD（v449 kp55/2、轮 kd1；FS/GETUP kp200/kd4）；AnyMotion：官方 affine PD + PMSM | **全部** 官方 affine PD（固定 kp/kd：102.644/150.018，6.5345/9.5504，轮 kd 0.5）+ 每 5 ms PMSM 裁剪；**不再按技能改 kp/kd** |
| 世界 | 14×12 m 地图 | **保留**同一地图（不换成官方无限平面） |
| AnyMotion | 官方机器人 + 官方环境；本机机器人站在旁边；每 clip 切选项/接触/掩码 | 同一机器人/环境；仅参考帧 0 重置 + 空地播放；**无需切换** |
| 旧机器人 | 默认模型含两台机器人 | 退役（`flat/as2w_scene.xml` 保留作回退） |
| 状态 | 已验证、线上运行 | **待迁移**：方案见 `docs/global-unify-mjlab-plan-20261216.md`；需先确认 §8 前置决策 |

---

## 7. 使用

```bash
# A. 校验归档
tar -xzf dist/as2w-official-mjlab-20261216.tar.gz && cd as2w-official-mjlab-20261216
sha256sum -c SHA256SUMS

# B. 官方场景 104 复验（在包根目录；需要 mujoco + onnxruntime + numpy）
python tools/anymotion_run.py --all --headless --out /tmp/any.csv --compare eval/anymotion/official_skills.csv

# C. 加载官方机器人独立 MJCF（嵌入任意世界；mesh 来自 ../flat/meshes）
python - <<'EOF'
import mujoco
m = mujoco.MjModel.from_xml_path("official_mjlab/robot_as2w_official.xml")
print(m.nq, m.nv, m.nu, m.opt.timestep, m.opt.integrator)   # 23 22 16 0.005 3(implicitfast)
EOF

# D. 当前双合同基线（完整 as2w-fsm 仓库；本包不含 FSM 代码/权重）
./run.sh --headless --script "FACTORY_STAND:0.6,ANYMOTION:100:3"
./run.sh --list-skills

# E. 重新生成此包
python tools/pack_official_mjlab.py
```

配置读取入口：`official_mjlab/official_mjlab.json`；人类摘要：本文件；迁移：`docs/global-unify-mjlab-plan-20261216.md`。

---

## 8. 全局统一迁移（摘要；详见迁移方案）

**范围**：机器人模型、环境选项、接触/碰撞、控制（官方增益 + PMSM）、AnyMotion 运行方式 → 全部官方 mjlab 合同；**世界地图保留**；旧机器人/双合同代码作为回退保留。

**关键影响**（`docs/global-unify-mjlab-plan-20261216.md` 有完整清单）：
1. `Sim`/控制层改造：`robot/*` 映射、affine PD + PMSM 子步裁剪、`decim=4`、去掉按技能 kp/kd（FS/GETUP 的 200/4 不再可用）、自碰撞/armature/primitive 碰撞生效。
2. **v449 家族**：其运行时合同是 kp55/kd2/轮 kd1 + 1.25 ms Euler + 本机机器人模型；换成官方合同后按 AGENTS §1.2 属于**新版本**，旧评估不可复用 → 需重新评估/重训（新 policy_id）。
3. **GETUP**（v1.8 hybrid：kp200/kd4、by-type 顺序、本机 obs/动作约定）：需重新验证/可能重训。
4. **BACKFLIP / SIDEFLIP / SPIN / TRICKS / STUNT 11**：tape/落点保持/时序需重调；实测仅换环境就已出现落点 0.57 m、侧空翻相位变化、楼梯横漂 0.53 m。
5. **楼梯辅助/入口门控/guard/stand-blend 阈值**：按新机器人/环境重新标定。
6. **AnyMotion**：预计保持 104/104（A 变体即官方配置 + 同世界）；迁移后省去选项/接触/双机器人切换，直接同机器人运行。

**前置决策**（需确认后才开始迁移，见迁移方案 §7）：旧基线是否保留回退；v449/GETUP 是否允许按新合同重训/新 policy_id（或仅重验并明确标注"未重训"）；技能范围（全部 vs 分批）；AnyMotion 播完是否回原位置；官方增益是否为唯一增益（建议是）；世界地图是否保留（建议是）。

**已就绪**：本包 + 差异分析 + 4×104 配置实验 + 本机技能双环境实验 + 迁移方案 + 基线 tag/commit。**未开始**：任何模型/控制/技能迁移改动。

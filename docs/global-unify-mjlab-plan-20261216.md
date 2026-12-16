# 全局统一成官方 mjlab 配置 —— 迁移方案（2026-12-16）

> **状态更新（2026-12-16 晚）**：本方案**未采用/已停止**。统一迁移在验收门失败（v449 楼梯/入口/旧石阶、STUNT 2/4/5/6/8/11；根因 primitive 碰撞机器人 + 训练合同失配）后，按用户决定回退：**FSM 用原本体配置**，**官方 AnyMotion 单独脚本（长程、不回起点）**。结果见 `docs/fsm-original-anymotion-split-20261216.md`，迁移证据见 `docs/global-unify-migrate-status-20261216.md`。


> **状态**：用户 2026-12-16 决定"干脆全局统一成官方 mjlab 配置"；按要求**先完成官方配置/资产打包与总结**（`official_mjlab/README.md`、`official_mjlab/official_mjlab.json`、`official_mjlab/robot_as2w_official.xml`、`dist/as2w-official-mjlab-20261216.tar.gz`）。
> **迁移尚未开始**：本文件是执行方案；开始前需确认 §7 前置决策。
> **基线/回退**：`as2w-fsm` commit `fe16cae`（双合同：本机 Y23 机器人 + FSM 环境；AnyMotion 用官方 `robot/*` + 官方环境，世界地图内运行）；旧模型 `flat/as2w_scene.xml` 保留。当前 P3 GUI 运行基线（PID 2571425），基线回归全绿。

---

## 0. 目标与边界

**目标**：FSM 内**所有**运动（FACTORY_STAND、FLATWALK v449 家族、GETUP、BACKFLIP、SIDEFLIP、SPIN、TRICKS、STUNT 11、楼梯/入口/guard，以及 AnyMotion 104）都跑在**官方 mjlab as2w 配置**上：

1. **机器人模型** = 官方 `robot/*`（26 kg；base 10.08 + JT128 0.5；31 个 primitive 碰撞体 condim 6、solref 0.01；armature hip/thigh 0.026、calf 0.038；自碰撞开启 + 8 条 excludes；16 关节 + 自由根；`default_q=[0,0.9,-1.8,0]`）。
2. **环境** = 官方选项：`timestep=0.005`、`implicitfast`、`iterations=10`、`ls_iterations=20`、`tolerance=1e-8`、`cone=pyramidal`、`solver=newton`；50 Hz = 4×5 ms。
3. **接触** = 官方：地形 solref 0.02 + 机器人 0.01 → 接触 solref **0.015**；摩擦 1.0（逐元素 max）；condim 6；自碰撞按官方 8 excludes。
4. **控制** = 官方 affine PD 执行器（固定官方增益：hip/thigh kp 102.644 kd 6.53451、calf kp 150.018 kd 9.55044、轮 kp0/kd0.5）+ **每 5 ms 子步 PMSM 包络裁剪**；**不再按技能改 kp/kd**（FACTORY_STAND/GETUP 的 kp200/kd4 不再存在）。
5. **AnyMotion** = 同一机器人/环境/世界；只做"参考帧 0 重置 + 空地播放"，**不再切换选项/摩擦/solref/碰撞掩码**，不再有"第二台机器人站在旁边"。
6. **世界地图保留**：仍是我们的 14×12 m 统一地图（`flat/as2w_scene.xml` 的地形/楼梯/沙泥/碎石/障碍/墙）；不换成官方无限平面。

**非目标**：
- 不改 AnyMotion 策略/104 条参考/验收口径（仍 104/104 strict、`|drot|<30°` 等）；
- 不改 FSM 的状态机结构、按键/手柄/队列/循环/长程调用语义、相机、日志；
- 不做真机/CPRO/C++ 对拍（保持 SIM_ONLY）；
- 不把本机世界地图替换为官方场景；不删除旧资产/旧模型（回退用）。

---

## 1. 统一前后对照

| 项 | 当前（`fe16cae` 双合同） | 统一后（目标） |
|---|---|---|
| FSM 机器人 | 本机 Y23：18 个 STL 网格碰撞（condim 3、无 armature、自碰撞关；有轮 damping 0.5 被清零） | 官方 `robot/*`：31 primitive（condim 6、solref 0.01）、armature 0.026/0.038、自碰撞开 + 8 excludes |
| 世界模型 | `flat/as2w_scene_any.xml` = 世界 + 本机 Y23 + 官方 `robot/*`（两台） | 新单机器人模型（建议 `flat/as2w_scene_official.xml`）= 世界 + 官方 `robot/*`（一台）；旧模型留作回退 |
| 选项 | FSM：`dt 0.00125 Euler iters 100 ls 50`；AnyMotion 临时切 `dt 0.005 implicitfast 10/20` | 全局 `dt 0.005 implicitfast 10/20 tol 1e-8` |
| 接触 | FSM：solref 0.007；AnyMotion：0.02（接触 0.015）；播放时切地形/本机 solref | 全局官方：solref 0.02（接触 **0.015**）、µ 1.0、condim 6 |
| 控制 | FSM：`<motor>` 力矩 + 软件 PD（v449 kp55/kd2、轮 kd1；FS/GETUP kp200/kd4；轮 kd4/2）+ 软件力矩/速度裁剪；AnyMotion：官方 affine PD + PMSM | 全局官方 affine PD（固定 kp/kd）+ 每 5 ms PMSM 裁剪；所有技能输出 = 12 腿位置 + 4 轮速度目标 |
| 站姿/初始 | FSM `STAND=[−0.15,0.60,−1.20]*4`（z 0.45）；AnyMotion `default_q=[0,0.9,−1.8,0]`（参考帧 0） | 技能仍输出各自目标位置；官方机器人关节范围/轴向相同 → 目标值可复用；初值/站姿按新机器人重新标定（见 §2.2/§3） |
| AnyMotion | 官方机器人瞬移空地、本机机器人站旁边、每 clip 切环境/掩码；播完恢复 | 唯一机器人到空地参考帧 0 跑；播完回 FSM（位置策略见 D4）；**零切换** |
| 旧机器人 | 默认模型成员 | 退役；`--model flat/as2w_scene.xml` + `as2w_scene_any.xml` + 基线代码作为回退保留 |
| 回退 | — | 基线 commit `fe16cae` + 打包归档 `dist/as2w-official-mjlab-20261216.tar.gz` |

---

## 2. 影响面与改动清单

### 2.1 模型/世界（`flat/`）

- 新增生成脚本（建议 `flat/make_official_scene.py`）：`flat/as2w_scene.xml`（世界）+ `official_mjlab/robot_as2w_official.xml`（官方机器人，或直接复用其中的 body/asset/actuator/contact 子树）→ `flat/as2w_scene_official.xml`。
  - 可直接复用 `flat/make_any_scene.py` 的拼接逻辑，但**不加入**本机 `base_link` 子树；`robot/*` 成为唯一机器人。
  - 保留 `flat/as2w_scene_any.xml`、`flat/as2w_scene.xml`、`make_world.py`、`make_any_scene.py` 不变（回退/历史证据）。
- 世界地图/地形/楼梯/相机不变；`flat/meshes/*.STL` 继续作为官方视觉网格（+ 旧机器人回退用）。
- 初始 qpos：官方机器人 `qpos0` 在 (0,0,0.45)（或按模型 body pos）；FSM 启动时设到 `STAND` 姿态（沿用 `[−0.15,0.60,−1.20]*4` 或重新标定），`qacc_warmstart` 清零。
- 默认 `--model` 切换到统一模型；`--model flat/as2w_scene_any.xml`/`flat/as2w_scene.xml` 仍可运行（回退；旧 `Sim` 双合同代码保留路径或由 git 回退）。

### 2.2 控制层（`as2w_fsm.py::Sim`）

- 机器人索引：`CANON` → `robot/<joint>_joint`；`base` = `robot/base_link`；`qadr/vadr` 由名字取；`act` 16 个 `robot/*` 执行器；`torque` 模式与 `_torque` **移除**（官方是 affine 位置/速度 PD）。
- `apply(target16)`：腿 `ctrl=target`（位置）、轮 `ctrl=target`（速度）；`step()`：每子步先按官方 PD + PMSM 包络裁剪写 `ctrl`（复刻 `any_motion_core._pmsm_clip_ctrl`，用官方 `kp/kd/tau_max/w_max/knee`），再 `mj_step`；`decim=4`（5 ms × 4 = 20 ms）。
- `set_gains`/`kp16/kd16/effort16`/`set_damping_only`/`_blend` 的增益部分：官方增益固定 → 改为无操作/断言；FSM 的 `kp_cur/kd_cur/kp_from/kd_from/blend` 只保留"目标平滑/状态混合"（若仍需要），**不再改模型增益**。
- `reset/teleport`：重置官方机器人 qpos/qvel（联合位置仍用 FSM 的 STAND/技能初值）；`qacc_warmstart=0`；官方 `init_state` 仅作参考。
- 去掉 `Sim` 对本机机器人做的碰撞掩码/地形 solref 加硬/轮阻尼清零/`official_*` 双机器人逻辑；碰撞/接触完全按官方 MJCF（primitive、condim 6、solref 0.01、8 excludes、自碰撞开）。
- 保留 FSM 的 `self_stepped`、颜色显示（force 配色按官方执行器力矩/额定）、日志等；`Sim.step` 的轮角折叠可保留。
- AnyMotion 播放：`AnyMotionWorld` 简化（去掉 `set_official_robot` 双机器人掩码、`enter_mode/leave_mode` 选项/摩擦/solref 切换、`player.park` 到 (40,0)；当唯一机器人就是官方机器人时，直接 `place(clip, pad)`；播完按 D4 恢复）；`OfficialAnyMotion` 中选项/摩擦切换函数保留给独立场景 runner 或删除；`tools/anymotion_run.py` 不变（官方场景独立复验）。

### 2.3 FSM / 技能（需要重验的核心）

| 技能/资产 | 现状（基线） | 统一后的影响 |
|---|---|---|
| **FACTORY_STAND** | 本机机器人、kp200/kd4、接触 0.007 | 官方 kp/kd + condim6/自碰撞；站姿/刚度/高度/收敛需重测；`STAND` 目标可能需微调；FS 不再有 200/4 的"硬站" |
| **FLATWALK v449**（及 v446/447/448/441/398 等回退） | 本机机器人、kp55/kd2/轮 kd1、1.25 ms Euler、接触 0.007；`actual_runtime_flags` 对应本机合同 | **按 AGENTS §1.2：运行时开关/增益/机器人/环境变了 = 新版本**；旧评估不可复用。需重新评估（很可能需重训/新 policy_id）；obs 计算（q/dq/相对重力/base 角速度/上一动作/轮速等）需按官方机器人重接；楼梯入口/门控/限速/停起参数重标定 |
| **GETUP**（v1.8 hybrid） | kp200/kd4、轮 kd2、by-type 顺序、本机 obs/默认姿态/时序 | obs/动作/执行器动力学全变 → 重验，很可能需重训；起身时长、落地/扭转/卡住姿态重测；`OBS_DEFAULT12`/默认姿态按官方 `default_q` 或新站姿重定 |
| **BACKFLIP / SIDEFLIP** | 参考 tape/landing hold/时序，按本机机器人+1.25 ms 环境调过 | 实测仅换 mjlab 环境（同本机机器人）落点就偏 0.57 m、侧空翻 3.6 s 未回站定；换官方机器人+自碰撞+armature 还会再变 → 需重调 tape/保持/起跳/落地检测 |
| **SPIN / TRICKS / STUNT 11** | tape/参考+时序 | 重验/重调（同环境变化） |
| **楼梯辅助 / 入口对正 / 自动爬完** | 门控阈值按本机机器人/环境调过 | 实测换环境横向漂 0.53 m；入口/居中/松杆/倒车/减速门控需重标定；`test_stair_assist` 全矩阵重跑 |
| **guard / stand_arm / flip_arm / rest 阈值 / blend** | `FLIP_REST_V/UP`、upright 0.53/0.45、stand 混合、FS 3 s blend 等 | 重新标定；`blend` 含义变化（仅目标平滑）；跌倒/自起判定重测 |
| **AnyMotion 104** | 官方机器人+官方环境（当前已保真） | 统一后更简单（同机器人/环境）；预计仍 104/104，需用统一模型重跑 in-world 单会话 104 与指标对照 |

### 2.4 测试/文档

- 新增 `tests/test_unified_model.py`（官方机器人模型/环境/接触/自碰撞/增益/PMSM 与 `official_mjlab.json` 一致；`robot_as2w_official.xml`/统一模型参数对比）。
- 改写 `tests/test_anymotion_world.py`：模型等价测试（组合 vs 单机器人）→ 统一模型直接验证；队列/循环/清理保留；AnyMotion 104（或抽样）在统一模型下 strict；播完位置恢复按 D4。
- `test_flip_chain`、`test_stair_assist`、`verify_v441`、`verify_v398`、`test_entry_v449`、`test_gamepad_unit`、`test_mimic_combo`、PTY/虚拟手柄 E2E、P3 GUI：按新合同重跑/更新期望与门限（记录新基线数字）。
- 文档：`README.md`（默认配置/按键/限制/历史）、`official_mjlab/README.md`、`docs/anymotion-inworld-config-20261216.md`、本方案、`eval/anymotion/README.md`；写清"全局统一后，旧双合同仅作回退"。
- `official_mjlab.json → unification_target.status` 改为 `done` 并记录新基线 commit/hash。

### 2.5 策略/资产（`policies/`、`assets/`）

- **v449 家族**（`policies/v449.onnx` 等）：新运行时合同（官方机器人+官方增益+PMSM+5 ms）→ 需要新版本/新 policy_id；见 §5。
- **GETUP**（`policies/getup16/18` 等）：可能需重训；至少重验。
- **BACKFLIP/SIDEFLIP/SPIN/TRICKS/STUNT**：参考 npz/ONNX 保留，重调控制参数/hold/时序；若参考轨迹本身依赖本机机器人运动学（同关节范围/轴向 → 关节轨迹可复用），主要重调起跳/落地/保持与门限。
- 新增/更新各 `*_actual_runtime_flags.json` / `*_MANIFEST.json`（记录官方合同：robot model、env、gains、PMSM、world）。

---

## 3. 分阶段计划（每阶段独立可回退；遵循 AGENTS §3.1"一次只改一个变量"）

| 阶段 | 内容 | 退出条件（Gate） | 回退 |
|---|---|---|---|
| **S0 基线冻结** ✅ 已完成 | 打包官方配置/资产（`official_mjlab/` + `dist/`）；差异分析+实验；本迁移方案；基线 commit `fe16cae`；P3 基线已验证 | 包校验通过；基线测试全绿；文档齐全 | — |
| **S1 目标环境/模型探测**（只读实验，不改默认） | 生成 `flat/as2w_scene_official.xml`（世界+官方机器人）；写探测脚本：官方机器人直接跑现有技能（v449、FS、GETUP、翻、SPIN、TRICKS、STUNT、楼梯；动作目标仍按现策略输出，按官方 PD+PMSM 解释；选项/接触/自碰撞/armature 官方） | 产出"技能 × 通过/失败/漂移"矩阵（位置/姿态/时长）；AnyMotion 104 在统一模型下 strict 104/104；决定哪些技能可只重调、哪些需重训；确认 D1–D6 | 不改默认文件/代码；删除探测脚本即可 |
| **S2 控制层迁移**（默认模型切换 + Sim/AnyMotionWorld 改造） | 实现 §2.1–2.2；默认模型切统一模型；AnyMotionWorld 去切换；FSM 架构/按键/队列不变；先让 FACTORY_STAND + 平地直行（v449 现权重，**标注未重训/新合同**）+ AnyMotion 跑通 | `test_unified_model` 通过；AnyMotion in-world 104/104；FS/stand 稳定；平地直行无跌倒（或记录失败项）；P3 GUI 可用 | git revert / `--model flat/as2w_scene_any.xml` + 旧代码（tag） |
| **S3 技能重调/重验（非策略训练部分）** | 逐技能：FACTORY_STAND → FLATWALK 门控/停起/转向/楼梯入口与自动爬完 → 空翻（后/侧）→ SPIN/TRICKS/STUNT → guard/blend/阈值；每次只动一个技能，跑对应回归 | 各技能回归门通过（§4）：flip chain 18、stair 全矩阵、verify_v441/v398、entry 矩阵；记录所有门槛变化 | 每技能独立提交，可单独回退 |
| **S4 策略重训/新版本**（如 S1/S3 证明必要） | 对 v449 家族、GETUP（及其他必要策略）在官方合同下重训/重导出；新 policy_id/版本号；按项目门（v4x/entry/grid）完整评估；更新 manifest/actual_runtime_flags | 新策略在统一合同下通过 §4 全部门与专项评估；文档记录"新版本、新合同、评估证据" | 保留旧策略/回退模型；默认不切 |
| **S5 收尾/发布** | 清理双合同专用代码/文档；更新 README、`official_mjlab.json`、`unification_target.status=done`；新基线 commit + tag；P3 部署/GUI；归档更新（如需要） | 全量回归绿；P3 线上运行新基线；文档一致；旧回退路径说明清楚 | tag/commit 回退 |

> 规模判断：S1 约 1–2 天；S2 约 1–2 天；S3 视技能数量约 2–5 天；S4（若需重训）依赖训练机资源与训练周期，是最大不确定项。**S1 的结果决定 S4 范围**。

---

## 4. 验收门（统一后必须全过；数字以新基线重新记录）

| 领域 | 门 / 命令 | 通过标准 |
|---|---|---|
| AnyMotion | 官方场景 `anymotion_run.py --all`；统一模型 in-world 单会话 104（`ANYMOTION:i:1` ×104） | 104/104 tracked & strict；通过/失败与 `official_skills.csv` 104/104 一致；与官方指标偏差保持在"官方配置"量级（drot ≤0.01°、z ≤1 mm、xy ≤5 mm 目标；不劣于当前 A 变体 0.007°/3.6 mm）；本机机器人（即官方机器人）播完稳定 |
| FLATWALK v449 | `verify_v441` 网格/停起/转向/侧移/楼梯 B,C/碎石/圆锥/障碍带；`test_entry_v449` 入口矩阵；速度包络 vx+1.2/−0.8、vy±0.4、wz±0.8；不跌倒 | 各项通过率不劣于基线（记录新数字）；无新增跌倒；入口/自动爬完正常；如换新策略 → 新 policy_id 全套评估 |
| 楼梯 | `test_stair_assist` 全矩阵（入口偏航/近距/临时指令/台阶上松杆倒车转向横移/慢速/B,C/旧石阶/平地不误触/障碍带） | 全部 OK（同基线项目）；记录新横向/落点/up_min |
| 空翻 | `test_flip_chain` 18 场景；单次/连续后空翻、侧空翻；落地保持/连续队列 | 同基线通过项；末态 FACTORY_STAND、upright≥0.95；无新增摔倒 |
| GETUP | 各摔倒姿态（含楼梯、扭转、卡住）起身；时长；PASSIVE→GETUP→FS | 全部起身成功；时长记录（不劣于基线或明确接受）；不反复倒 |
| SPIN/TRICKS/STUNT | 各自回归（原测试/脚本）；连续执行；guard 豁免 | 全部通过；无新增跌倒；时长/落点记录 |
| guard/切换/队列 | 倾倒保护、stand_arm/flip_arm、FS/FLATWALK 切换、空翻队列 ≤5、AnyMotion 队列 ≤24、循环、打断 | 行为与基线一致（阈值可调但需文档化）；无"切换中摔倒" |
| 手感/交互 | PTY 键盘 E2E、虚拟 DualSense E2E（R2/L2/R3/L3/Select/Start/方向键）、`--list-skills`、`--headless --script` | 全部动作/组合键正确；无异常退出；GUI 日志无 Traceback |
| 模型/合同 | `test_unified_model`：统一模型 = 官方机器人参数（质量/惯量/关节/armature/碰撞/condim/solref/摩擦/excludes/增益/PMSM/选项）；`official_mjlab.json` 一致 | 逐项一致；`robot_as2w_official.xml` 与统一模型的机器人参数一致 |
| 线上 | P3 部署 + GUI 重启 + `gui.log` 无报错；AnyMotion 单 clip；手柄实测 | 与基线相同的部署/观测标准 |
| 回退 | `--model flat/as2w_scene_any.xml` 或切回 `fe16cae` 可跑原基线 | 回退路径可用；文档写明 |

**证据留存**：每次门测试输出/CSV/日志进 `eval/` 或 `docs/`；README 历史追加；写清 commit/模型 hash/命令。

---

## 5. 训练合同与版本合规（AGENTS §1.2 必须遵守）

1. 当前 v449 的运行时合同 = 本机 Y23 机器人 + `kp55/kd2`（轮 `kd1`）+ 1.25 ms Euler + 接触 0.007（见 `policies/v449*` manifest / `actual_runtime_flags`）。统一后 = 官方机器人 + 官方 affine PD（kp102.644/150.018、kd6.5345/9.5504、轮 kd0.5）+ PMSM + 5 ms implicitfast + 接触 0.015。
2. **任何开关/增益/机器人/环境差异 = 新版本**：必须新建 policy_id/版本，重跑回放/仿真评估；**不得复用旧评估结果**。v449 即使"看起来还能走"，也只能作为"新合同下重新评估的新版本"，并标注是否重训。
3. 需列入重验/重训清单（以 S1 矩阵为准）：
   - `v449`（及保留的回退 `v446/447/448/441/398/...`，如仍发布）；
   - `getup`（v1.8 hybrid；obs/动作/默认姿态/增益均变）；
   - `backflip`（ONNX/tape 控制）、`sideflip`（actor/tape）、`spin`、`tricks`、`stunt*`（如保留）；
   - 任何 `flatstep/landing/bipedstand/glide/stair20/b22v3b2` 等仍被引用的策略/权重。
4. 若重训：需在训练环境复刻统一合同（官方机器人模型 + 官方增益/PMSM + 5 ms + 本世界地图或相应训练地形），产出新 policy_id、manifest、`actual_runtime_flags`、评估证据；训练资源/排期见 §7 D2。
5. 若只重验不重训：必须明确记录"**未重训、新合同、通过率 x/y**"，不得称"已验收/可上机"；按 §4 门决定是否可接受。

---

## 6. 风险与缓解

| 风险 | 证据/原因 | 缓解 |
|---|---|---|
| v449 在官方合同下性能下降/不稳 | 训练合同是 kp55/2 + 1.25 ms + 本机模型；仅换环境时已见轨迹漂移（空翻落点 0.57 m、楼梯横漂 0.53 m） | S1 先量化；不达标则重训（S4）；保留旧合同回退 |
| GETUP 失效/变慢 | obs/动作/默认姿态/增益/kp200→官方 kp 差异；自碰撞/primitive 接触 | S1 测试；重调/重训；保留旧回退 |
| 空翻/侧空翻落点/时序漂移 | 环境+机器人模型（自碰撞、armature、primitive 碰撞）变化 | 重调 tape/hold/落地检测；扩大回归矩阵 |
| 楼梯/入口门控失效 | 横向漂移/速度响应变化 | 重新标定入口/居中/松杆/减速门限；全矩阵回归 |
| 自碰撞/primitive 碰撞接触改变 | 本机自碰撞关、mesh condim3；官方自碰撞开+condim6 | S1 观察碰撞/穿透/卡住；必要时文档化并重调；不私自关闭官方自碰撞（那会违背"官方配置"） |
| PMSM 包络/扭矩饱和 | 旧 FSM 是力矩+速度切/力矩裁剪；官方每 5 ms PMSM 裁剪（knee 0.70） | 记录 max_pmsm_env / 饱和；必要时重调策略或确认官方合同下正常 |
| 5 ms 控制 vs 1.25 ms 的时序 | 空翻/起身/落地检测的定时常数按 50 Hz 控制写；子步数变化影响接触稳定性 | 保留 50 Hz 控制；S3 重调时序；对比 up_min/落点 |
| 世界摩擦/地形不变但接触变软/硬 | 接触 solref 0.007→0.015、condim 3→6 | S1 在沙/泥/楼梯/碎石/圆锥/障碍带逐项测；必要时仅记录差异（不私改官方接触） |
| 回退复杂 | 双合同/单合同两套模型与代码 | 基线 tag/commit + 旧模型文件保留；每阶段独立 commit；S5 前不删除旧路径 |
| 训练资源不足 | 若需重训 v449/getup | 先做 S1/S3 能做的重验/重调；重训作为 D2 决策与排期 |

---

## 7. 开始迁移前需确认（D1–D6）

| # | 决策 | 建议 | 影响 |
|---|---|---|---|
| **D1** | 旧机器人/双合同回退是否保留（`flat/as2w_scene.xml`、`as2w_scene_any.xml`、旧代码路径/tag） | **保留**（只读回退；默认切统一模型） | 回退能力/仓库大小/维护 |
| **D2** | v449 家族 & GETUP 是否允许按新合同**重训/新 policy_id**？还是先只重验+重调并标注"未重训"？ | 先 S1 量化；不达标再按新版本重训（训机资源/排期需定） | 是否能把"训练合同一致"做实；周期/资源 |
| **D3** | 迁移范围：全部技能（FLATWALK/FS/GETUP/翻/SPIN/TRICKS/STUNT）一次统一，还是先 `FACTORY_STAND + FLATWALK + AnyMotion`，其余分批？ | 分阶段：核心行走/站立/AnyMotion 先，翻/起身/特技随后（仍是同一官方合同，只是逐项验收） | 周期/风险 |
| **D4** | AnyMotion 播完位置：保存 AnyMotion 前的位置/状态，播完**回原位置**（推荐），还是留在空地站定？ | 回原位置 + FACTORY_STAND（保持"在 FSM 世界里反复调用"的连续性） | 连续调用/走位体验；实现复杂度 |
| **D5** | 世界地图是否保留（不换成官方无限空地） | **保留**（14×12 m 地图是 FSM 的核心场景） | 迁移范围 |
| **D6** | 官方固定增益是否作为**唯一**增益（不再允许 FS/GETUP 用 kp200/kd4 等按技能增益）？ | **是**（否则不叫"官方 mjlab 配置"；FS/GETUP 需按官方 kp/kd 重调/重训） | FS/GETUP/翻的可行性与重调量 |

> 确认后即可从 **S1（目标环境/模型探测，只读）** 开始；S1 的矩阵会把 D2/D3 的工作量具体化。

---

## 8. 回退方案

1. **代码/模型回退**：`git checkout fe16cae`（或新 tag `baseline-dual-contract`）；`flat/as2w_scene_any.xml`、`flat/as2w_scene.xml` 保留；`official_mjlab/` 与 `dist/` 保留作为官方配置冻结包。
2. **运行期回退**（若 S2 后仍保留旧路径）：`./run.sh --model flat/as2w_scene_any.xml` 运行旧双合同（需保留对应代码分支；若 S5 清理则用 git 回退）。
3. **数据回退**：官方 104 参考/策略/场景/机器人 XML 已冻结在 `dist/as2w-official-mjlab-20261216.tar.gz`，SHA-256 可校验；旧基线评估/日志在 `eval/`。
4. **回退验证**：回退后跑 `tests/` 基线套件 + P3 GUI + 单 clip AnyMotion，确认与 `fe16cae` 行为一致。

---

## 9. 证据索引

- 官方配置/资产包：`official_mjlab/README.md`、`official_mjlab/official_mjlab.json`、`official_mjlab/robot_as2w_official.xml`、`official_mjlab/provenance.json`、`dist/as2w-official-mjlab-20261216.tar.gz`（+.sha256）
- 配置差异/为什么双合同：`docs/anymotion-inworld-config-20261216.md`
- 配置实验（4×104 + 本机技能双环境）：`eval/anymotion/config_experiments_20261216/`
- 本体世界 104 复跑：`eval/anymotion/inworld_rerun.csv`、`inworld_rerun_20261216.log`
- 官方复验：`eval/anymotion/official_skills.csv`、`official_*_cpu_eval.json`、`xml_scene_rerun.csv`
- 基线 commit：`fe16cae`；P3 线上：`/home/robot/as2w_fsm`（GUI PID 2571425，2026-12-16）

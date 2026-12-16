# 全局统一官方 mjlab 配置 —— 迁移状态（2026-12-16，进行中）

> **最终结果（2026-12-16 晚，用户决定）**：统一迁移**已停止并回退** —— FSM 回到**原本体配置**（世界 + 我们的 Y23 机器人 + 原 FSM 环境/增益；楼梯等已验收能力全部恢复），官方 AnyMotion 改为**独立长程脚本** `anymotion.py`/`run_anymotion.sh`（官方场景/机器人/环境；播完不回起点、位置累积）。本文件保留为迁移尝试的完整记录（阻塞项/根因/证据）；当前方案见 [`fsm-original-anymotion-split-20261216.md`](fsm-original-anymotion-split-20261216.md)。归档分支：`unify-official-mjlab`（`4126963`）。
>
> **状态**：**IN PROGRESS**。迁移在分支 `unify-official-mjlab`（本地 + 远端）上进行；**`main` 与 P3 线上仍是双合同基线 `f38ea78` / tag `baseline-dual-contract`**（未合并、未切线上）。
> 原因：核心已迁移且 AnyMotion / 平走 / 空翻 / 侧空翻 / 旋转 / 起身 / 部分特技 / 队列循环通过，但 **v449 楼梯/入口/石阶/慢速爬楼** 与 **部分 STUNT** 在统一官方机器人+环境下**未通过验收门**（诊断确认需按新合同重训/重导策略，见 §4/§5）。按 AGENTS §1.2/§1.3 不得把未过门的版本切为默认或宣称完成。
> 前置包（迁移前冻结）：`official_mjlab/` + `dist/as2w-official-mjlab-20261216.tar.gz`（仍为迁移前基线快照，SHA 校验不变）。迁移方案：`docs/global-unify-mjlab-plan-20261216.md`。

---

## 0. 采用的决策（用户"开始迁移"，按方案建议默认）

| # | 决策 | 采用 |
|---|---|---|
| D1 | 旧机器人/双合同回退 | **保留**：`git tag baseline-dual-contract`（`f38ea78`）；旧模型 `flat/as2w_scene.xml`、`flat/as2w_scene_any.xml` 保留 |
| D2 | v449/GETUP 重训 | 先 S1 探测：**确认必需**（v449 楼梯；STUNT 残差）；重训/新 policy_id 为 S4 下一步 |
| D3 | 迁移范围 | 分阶段：先 `FACTORY_STAND + FLATWALK(平地) + AnyMotion + 翻/旋转/起身`，楼梯/STUNT 逐项验收 |
| D4 | AnyMotion 播完位置 | **回原位置**：进入前保存 qpos/qvel；播完/abort 恢复原姿态、FSM 留 FACTORY_STAND |
| D5 | 世界地图 | **保留** 14×12 m 地图 |
| D6 | 官方固定增益 | **唯一增益**：移除按技能 kp/kd（v449 55/2、FS/GETUP 200/4、翻 120→200 等）；仅 PASSIVE 安全态用阻尼模式 |

---

## 1. 已完成的代码/模型变更（分支 `unify-official-mjlab`）

| 文件 | 变更 |
|---|---|
| `flat/make_official_scene.py`（新）→ `flat/as2w_scene_official.xml`（新，64 KB） | 统一模型 = 我们的世界地图 + **仅官方 `robot/*` 机器人**；官方 18 网格 / 16 执行器 / 8 excludes / keyframe；`<option timestep=0.005 integrator=implicitfast iterations=10 ls_iterations=20>`；移除旧 Y23 机器人 body/mesh/actuators；**无任何运行时掩码/solref/摩擦/增益改写** |
| `as2w_fsm.py::Sim` | 重写为统一官方合同：`robot/*` 索引；16 个 `<general>` affine PD（kp/kd/forcerange 直接读模型，官方固定）；50 Hz = 4×5 ms；**每 5 ms 子步 PMSM 包络裁剪**（`_pmsm_clip`，knee 0.70、w_max 25/25/16.67/98.47）；`set_gains()` 忽略技能参数并恢复官方增益；`set_damping_only()` 仅 PASSIVE（安全态）；删除双机器人掩码/solref/轮阻尼/`set_official_robot`/`enter_mode` 等 |
| `as2w_fsm.py::AnyMotionWorld` | 去掉双机器人/环境切换/停放；**唯一机器人就是 AnyMotion 机器人**：会话开始保存 qpos/qvel → 空地 (6,−8) 参考帧 0；每帧 4×5 ms 官方 PWM/PMSM 子步；队列≤24/循环/重放/打断不变；结束或 abort **恢复保存姿态**；相机跟机器人 |
| `as2w_fsm.py::FSM._blend` | 只保留目标交接 blend；不再按技能改增益（`set_gains` 恢复官方；PASSIVE 例外） |
| `as2w_fsm.py::Spin` | 去掉自定义 1 ms 物理/自步进；`SUBSTEP=True` 用官方 5 ms 物理 ×4 子步（200 Hz 内环） |
| `as2w_fsm.py::Backflip` | `REF_SCALE=1.2`（参考 tape 绕 STAND 放大 1.2）；`HOLD_FRAME=60` 保持；旧 120→200 落点增益不再可用，改由官方 PD 完成 |
| `as2w_fsm.py::SideFlip` | 使用完整 120 帧 tape（`H_START_FRAME=120`、`H_WAIT_MAX_S=0.05`）：旧 gain-scheduled catch/rise hold 在固定官方增益下失效；改为 tape 落地后交回 FACTORY_STAND |
| `as2w_fsm.py::FSM` | `FLIP_REST_UP=0.995`（旧 0.90）：侧空翻落地后残余 roll ~8° 衰减慢，过松的"站定"判据会让排队后空翻带着 roll 起飞而倒；收紧后多翻序列通过 |
| `as2w_fsm.py` 默认 | `--model` 默认 `flat/as2w_scene_official.xml`；旧模型/双合同提示回退 tag；状态文案改为官方 PD 固定增益 |
| `tests/test_anymotion_world.py`（重写） | 统一模型合同校验 + in-world strict + 姿态恢复 + 队列/循环/abort + 选项/接触不被切换 |
| `tests/test_mimic_combo.py` | `test_inworld_defaults` 改为统一模型断言（默认模型/无双合同机制/旧模型保留回退） |
| `tests/test_flip_chain.py`、`test_stair_assist.py`、`verify_v441.py`、`test_entry_v447/448/449.py`、`test_stairs_lane.py`、`verify_v398.py`、`verify_y22.py`、`diag_*.py`、`extra449.py`、`replay_log449.py` | 默认模型改为 `flat/as2w_scene_official.xml`（可用 `AS2W_TEST_SCENE` 覆盖） |
| `flat/as2w_scene.xml`、`flat/as2w_scene_any.xml`、`flat/make_world.py`、`flat/make_any_scene.py` | 保留（回退/历史证据） |

**官方合同"零改写"核对**（`tests/test_anymotion_world.py::test_unified_model` + P3 实测）：`nq=23/nv=22/nu=16/njnt=17/nexclude=8`；机器人 26.000 kg；armature 0.026/0.026/0.038；31 个 primitive 碰撞体（condim 6、solref 0.01、contype/conaffinity=1）；8 excludes；执行器 hip/thigh kp 102.644 kd 6.53451、calf kp 150.018 kd 9.55044、轮 kp0/kd0.5；`dt 0.005 implicitfast iters 10 ls 20 tol 1e-8`；机器人-地面接触 **dim 6、µ 1.0、solref 0.015**；模型内**无**旧 Y23 `base_link`/网格碰撞机器人。

---

## 2. 验证结果（2026-12-16，P3；证据 `eval/migration_20261216/`）

### 2.1 通过 / 可用

| 项 | 结果 | 证据 |
|---|---|---|
| 统一模型合同 | 通过（见 §1 核对） | `test_anymotion_world.py` |
| **AnyMotion 104（统一模型，独立场景 runner）** | **104/104 tracked & strict；与 `official_skills.csv` 104/104 一致** | P3 运行 `anymotion_run.py --scene flat/as2w_scene_official.xml --all --headless --compare ...` |
| **AnyMotion 104（统一模型，in-world 单会话一个进程）** | **104/104 full+strict；51 s；结束 FS、z=0.4525、up=1.0；无 Traceback/abort** | `uni_inworld_all_104_20261216.log` |
| AnyMotion 2-clip in-world + 姿态恢复 | strict；播完回到保存姿态（qpos/q16 完全一致）；options/接触全程未变；FSM FACTORY_STAND | `test_anymotion_world.py` |
| 队列/循环/abort | `[2,100] → F2F_back360, Q2Q_jump, F2F_back360, Q2Q_jump`；abort 清队列+循环并恢复姿态 | 同上 |
| **FLIP 链** | **17 OK + 1 个故意 PASSIVE 场景**（与基线一致：`R1@1.0 then PASSIVE@1.6` 预期跌倒→GETUP；`test_flip_chain` 总 18 项） | `uni_flip_chain_20261216.log` |
| 单后空翻 | 结束 FS，up 1.0，z≈0.444，pos≈(5.89,−8.00)；zmax 0.712（旧基线 0.707） | 同上 / `diag_flip` 对照 |
| 单侧空翻 | 结束 FS，up 1.0，z≈0.447，pos≈(5.66,−6.96)；yaw 漂 −67°（旧 −36°）、横向位移 +1.1 m（旧 +1.3 m）——可接受但**行为变了**，需在 S3 记录/复核 | 同上 |
| 多翻序列（连续 2/3/5 次、含侧空翻→后空翻） | 全过（`FLIP_REST_UP=0.995` 后） | `uni_flip_chain` 第 3 组 |
| SPIN | 结束 FS，z 0.434、up 0.999（4×5 ms 内环） | `tune2.py` / `probe_unified_skills.py` |
| FACTORY_STAND | z 0.4517、up 1.0；低姿态恢复 z0=0.28 → 4 s 内站起 z 0.449 | `probe_unified_skills.py`、`tune_flips.py` |
| PASSIVE | 阻尼模式（kp=0、kd 腿 2/轮 0.5）；可被 GETUP 接起 | `test_unified_misc`/`probe` |
| GETUP（从 PASSIVE 倒下） | PASSIVE 2 s → GETUP → FACTORY_STAND（约 2.5 s），up 1.0 | `probe_unified_skills.py` |
| TRICKS（sit/shake/twist/jump） | 全部稳定（up 0.86–1.0；sit/shake 为蹲伏类动作；jump 回 FS） | `test_unified_misc.py` |
| 平地走（v449） | `verify_v441`：前/后/侧/转/组合 12 项 up_min≥0.996、速度跟踪正常；停 3 s 速度≈0；`test_stair_assist` 平地/走廊/障碍带项 OK | `uni_verify_v441`、`uni_stair_assist` |
| 碎石路/圆锥/障碍带碰撞 | 碎石 1.2 OK；cone1 1.2 up_min 0.832；障碍带碰撞测试 OK（绕开继续走） | `uni_verify_v441`、`uni_stair_assist` |

### 2.2 未通过（阻塞项；未达验收门）

| 项 | 结果 | 说明 |
|---|---|---|
| **实验室楼梯（17/15/15/13 cm）** | `verify_v441` lab 4/4 失败；lab yaw±10/15 8/8 失败；`test_entry_v449` 11 项 FALL（lab 全部 + flightB yaw−10/−15）；`test_stair_assist` lab 全失败；`v439` 兜底同样失败 | 机器人最多上到第 1–2 级（xmax≈1.0–1.3）后失稳/停滞 |
| **旧石阶（10 cm）** | `test_stair_assist` 全失败；`verify_v441` stones 1.2 失败 | 同上 |
| **flightB / 慢速爬楼 / 部分 yaw** | flightB 直行 2/3、yaw 6/8 可用；慢速 0.44 爬楼失败；`test_stair_assist` 7 OK / **46 FAIL** | 低台阶尚可，高台阶/低速不行 |
| **STUNT 11** | 5/11 稳定（STUNT、STUNT3、STUNT7、STUNT9、STUNT10）；**6/11 失败**（STUNT2、4、5、6、8、11：跌倒/未回 FS） | 旧残差 ONNX + tape 在新机器人/环境/PD/PMSM 下失配 |
| 其他未跑/未完成 | `test_stairs_lane`、`verify_v398`、`verify_y22`、`test_entry_v447/448` 未在统一模型下重跑；GETUP 多姿态（扭转/卡住/楼梯）未系统验证；AnyMotion 手柄/PTY E2E 未在统一分支重跑 | 需 S3/S5 补齐 |

### 2.3 根因诊断（楼梯）`diag_stairs_unified.py`（lab 楼梯，start (0,−3)、yaw 0、cmd 1.0、11 s）

| 变体（诊断用，非最终配置） | 结果 |
|---|---|
| base（官方配置） | fail（PASSIVE，xmax 0.87） |
| 换回旧增益 kp55/kd2（腿）+ 轮 kd2 或 kd1 | fail（xmax 0.87） |
| 官方腿增益 + 轮 kd1 | fail（xmax 0.87） |
| 关闭自碰撞（机器人 link self-collision） | fail（xmax 0.97） |
| 关闭自碰撞 + 旧增益 | fail（xmax 0.85） |
| 接触 solref 改回 0.007 | fail（xmax 1.00） |
| 去掉 armature | fail（xmax **1.24**，up_min 0.94——最好但仍上不去） |
| 关闭 PMSM 包络 | fail（与 base 相同） |
| 关闭楼梯辅助 | fail（xmax 1.27） |
| 降速/提速（0.6/0.85/1.2）、近距起步 x0=0.55 | 全部 fail |

→ 不是增益、PMSM、自碰撞、armature、接触 solref 或楼梯辅助参数单点造成的；**关键差异是机器人碰撞几何**（旧：STL 网格碰撞；官方：31 个 primitive + 圆柱轮 + condim6）以及 v449 与该机器人/环境的训练合同不匹配。换回旧增益/关闭 PMSM 也救不了 → **必须按官方机器人（primitive 碰撞）+ 官方环境/PD/PMSM 重新训练/导出 v449 家族**（新 policy_id，按 AGENTS §1.2）；STUNT 残差同理。这属于 S4 训练任务，不是本分支能靠调参解决的。

---

## 3. 已验证的手感/行为变化（需在 S3 文档化或重调）

| 项 | 旧基线 | 统一后（当前） |
|---|---|---|
| 后空翻 | zmax 0.707，落点 (5.90,−8.03) | zmax 0.712（REF_SCALE 1.2），落点 (5.89,−8.00)，结束 FS up 1.0 |
| 侧空翻 | 落点 (5.46,−6.68)，yaw −36° | 落点 (5.66,−6.96)，yaw −67°，横向位移 +1.1 m；结束 FS up 1.0 |
| 排队翻 | 侧空翻后立即后空翻 → 通过 | 需 `FLIP_REST_UP=0.995` 等待 roll 衰减；通过 |
| SPIN | 自定义 1 ms 物理/500 Hz 内环 | 官方 5 ms 物理/200 Hz 内环（`SUBSTEP=True`）；通过 |
| FS/GETUP/空翻增益 | 按技能 kp/kd（200/4、55/2、120→200） | **官方固定 PD**（102.6/150、kd 6.53/9.55、轮 0.5）；PASSIVE 阻尼例外 |
| 状态文案 | "kp200/kd4"、"kp55/2 wheelkd1" | 已改为官方 PD 固定增益说明 |

---

## 4. 下一步（S4，需决策/资源）

1. **v449 家族按官方合同重训/重导**（重点：楼梯 17 cm / 旧石阶 / 慢速 / 入口；平地已可）。训练环境须为：官方 `robot/*`（primitive 碰撞/armature/自碰撞/8 excludes）+ 官方 5 ms implicitfast + 官方 affine PD/PMSM + 我们世界地图（或相应训练地形）；新 policy_id + manifest + `actual_runtime_flags` + 完整评估（v441/v449 网格、入口矩阵、楼梯矩阵、楼梯 lane）。
2. **STUNT 残差**：按官方合同重训/重导，或从统一默认中移除 STUNT（需确认）。
3. **GETUP**：当前从 PASSIVE 可起身；需补多姿态（扭转/卡住/楼梯）与时长评估，必要时重训。
4. **TRICKS/SPIN/侧空翻**：行为已变但当前通过；S3 逐项记录/必要时微调（侧空翻 yaw 漂移可接受？）。
5. 全量回归：`test_flip_chain`（18 项，现 17 OK+1 故意 PASSIVE）、`test_stair_assist`、`verify_v441`/`v398`、`test_entry_*`、`test_stairs_lane`、AnyMotion 104 in-world、手柄/PTY E2E、P3 GUI。
6. 全过后：合并 `unify-official-mjlab` → `main`；切 P3 `/home/robot/as2w_fsm` 默认为统一模型；更新 `official_mjlab.json`/README（迁移完成状态）；打新 tag；旧基线保留回退。

---

## 5. 回退与复现

**回退**：
```bash
git checkout baseline-dual-contract      # = f38ea78（双合同基线；P3 当前线上）
# 或 git checkout main
```
旧模型 `flat/as2w_scene.xml`、`flat/as2w_scene_any.xml` 保留；P3 `/home/robot/as2w_fsm` 仍运行基线、GUI PID 2571425（实体 DualSense，自动识别）；统一版本预览在 `/home/robot/as2w_fsm_unified`（不占用 :1 窗口，headless 可直接跑）。

**复现（统一分支）**：
```bash
cd <repo> && git checkout unify-official-mjlab
python flat/make_official_scene.py                      # 重新生成 flat/as2w_scene_official.xml
python tests/test_anymotion_world.py                    # 统一模型合同+in-world AnyMotion+队列/循环
python tests/test_mimic_combo.py
python tests/test_gamepad_unit.py
python tests/test_flip_chain.py                         # 17 OK + 1 故意 PASSIVE
python tests/test_stair_assist.py                       # 当前 7 OK / 46 FAIL（已知阻塞）
python tests/verify_v441.py                             # 当前平地 OK / lab 楼梯失败
python tests/test_entry_v449.py                         # 当前 11 FALL（已知阻塞）
# AnyMotion 104（统一模型 in-world 单会话）
S=$(python -c 'print(",".join(f"ANYMOTION:{i}:1" for i in range(1,105)))')
./run.sh --headless --script "FACTORY_STAND:0.6,$S"
```
证据与诊断脚本：`eval/migration_20261216/`（日志、调参/诊断脚本、说明）。

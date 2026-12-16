# FSM 原配置 + 官方 AnyMotion 独立脚本（2026-12-16 晚，最终方案）

> **决策**：用户 2026-12-16 晚决定——**"按原本 FSM 本体配置做一个 FSM 脚本，官方 AnyMotion 单独做一个脚本"**。
> 结果：`main` 回退到 **FSM 原本体配置**（世界地图 + 我们的 Y23 机器人 + 原 FSM 环境/增益；楼梯/空翻/特技全保留）；官方 AnyMotion 104 动作改为**独立脚本** `anymotion.py` / `run_anymotion.sh`（官方场景/机器人/环境；**长程：播完不回起点、位置累积**）。
> 全局统一迁移（分支 `unify-official-mjlab`，`4126963`）**停止**并作为实验归档；迁移证据与阻塞项见 [`global-unify-migrate-status-20261216.md`](global-unify-migrate-status-20261216.md)、`eval/migration_20261216/`。

---

## 1. 为什么回到"FSM 原配置 + AnyMotion 独立"

- 全局统一尝试（`unify-official-mjlab`）在官方机器人+环境下：AnyMotion 104/104、平走低中速、后空翻/侧空翻、SPIN、FS/GETUP 通过；但 **v449 楼梯/入口/旧石阶/慢速爬楼**（`test_stair_assist` 7 OK/46 FAIL；`verify_v441` lab 楼梯 4/4、lab yaw 8/8 失败；`test_entry_v449` 11 FALL）与 **STUNT 2/4/5/6/8/11** 失败。诊断确认为 **primitive 碰撞机器人 + 训练合同失配**，需按官方合同重训（不是调参可解）。
- 用户选择：不牺牲 FSM 已验收能力（楼梯等）→ FSM 回到**原本体配置**；AnyMotion 用**官方配置单独跑**，并支持**长程、不回起点**。

## 2. 两个脚本

### 2.1 `as2w_fsm.py` + `run.sh`（FSM 原本体配置）

- 代码 = 提交 `b2f048c` 的 FSM（AnyMotion 并入之前、Stunt42 移除之后；即"原本 FSM"）。
- 模型 `flat/as2w_scene.xml`：我们的世界地图 + 我们的 Y23 机器人（18 STL 网格碰撞 + 轮子网格）；原 FSM 环境（1.25 ms Euler、iters100/ls50、接触 solref 0.007）；按技能增益（FS/GETUP kp200/kd4、v449 kp55/kd2 轮 kd1 等）。
- 能力：FACTORY_STAND/GETUP/PASSIVE/FLATWALK(v449 家族)/TRICKS/SPIN/BACKFLIP/SIDEFLIP/STUNT 11/楼梯对正+自动爬完/倾倒保护/队列空翻/运动日志/键盘+DualSense 手柄。**不再含 AnyMotion**（`y`/`R2` 组合键、`ANYMOTION` 脚本状态、`--list-skills` 均移除；`assets/anymotion`、`tools/anymotion_*` 仍保留给 AnyMotion 脚本/独立复验）。
- 保留旧测试：`verify_v441`、`test_flip_chain`、`test_stair_assist`、`test_entry_v447/448/449`、`test_stairs_lane`、`verify_v398`、`verify_y22`、`test_gamepad_unit`、`test_v398_unit` 等（原默认 `flat/as2w_scene.xml`）；`tests/test_mimic_combo.py`、`tests/test_anymotion_world.py`（in-world AnyMotion 测试）随功能移除。
- `flat/as2w_scene_any.xml`、`flat/make_any_scene.py`：双合同历史产物，保留但不再默认；`flat/as2w_scene_official.xml`、`make_official_scene.py` 仅存在于归档分支 `unify-official-mjlab`。

### 2.2 `anymotion.py` + `run_anymotion.sh` + `gamepad.py`（官方 AnyMotion 独立脚本，长程）

- 场景：`assets/anymotion/scene.xml`（官方 mjlab AS2-W 机器人 + 官方环境/PD/PMSM；mujoco 3.11）；mujoco 3.2.3 自动回退 `assets/anymotion/scene_323.xml`（3.2.3 兼容副本，物理/语义等价，104/104 strict 一致）。
- 合同：`obs_hist[1,10,60]+goal[1,470] → action[1,16]`；腿 `q0+alpha*a`、轮 `clip(alpha*a,±98.47)`；每 20 ms 控制帧 = 4×5 ms 物理子步 + 每子步 PMSM 裁剪；严格指标 `|drot|<30°、ori_end<30°、z_max<0.0874 m、xy_end<0.35 m、tracked_to_end`，与 `tools/anymotion_core.py`/官方 `eval.py` 一致。
- **长程（不回起点）**：
  - 播完**不回起点、不 park、不重置**；机器人停在 clip 结束位置；全部结束/退出后也留在终点。
  - **位置累积**：下一个 clip 以**当前机器人位置**为锚点（`anchor = 当前 root xy`；第一个 clip 用 `--start`，默认 (0,0)），把 reference 第 0 帧姿态放到锚点上再播；每个 clip 的 strict 仍相对自己的锚点计算 → 104 个动作的 strict 语义不变。官方场景是无限平面，长程不会碰边界/障碍。
  - **长程调用**：`--all`（1..104）、`--loop`（整段队列循环；单动作=重复该动作）、`--clips 100,2,103`、`--cycles N`（序列重复 N 轮）、`--duration SEC`（按仿真时间限时）、交互队列（≤256）、`r` 重放、`n/p` 上一下一、`f` 家族、`a` 全队列、`s` 停止并清空（留原地）、`R`/Start **显式**回起点（不会自动发生）。
  - **窗口交互**：终端/窗口按键 + DualSense 手柄（`gamepad.py` 从原 FSM 的 Gamepad 提取；`R2+□△○×L1R1` 直选 6 代表、`R2+←/→` 上一下一、`R2+↑/↓` 上/下一家族、`R2+R3`/`R3` 重放、`R2+L3`/`L3` 列表、`L2+R3` 循环、`X/PS/Select` 停止并清空（留原地）、`Start` 显式回起点）。
  - **无窗口**：`--headless --all --out CSV --compare official_skills.csv`；`--all --cycles 10 --headless`（1040 clip 长程）；`--all --loop --duration 300 --headless`。
- 与 FSM 完全解耦：不需要 FSM 进程/世界/组合模型；`as2w_fsm.py` 不需要官方机器人；两者可各开各的窗口/终端。

## 3. 验证（2026-12-16 P3；证据 `eval/fsm_anymotion_split_20261216/`）

### 3.1 FSM 原配置恢复（对比基线）

| 项 | 结果 |
|---|---|
| `verify_v441` | 与基线逐行一致：平走 0.4/0.8/1.0/1.2 → +0.437/+0.748/+0.914/**+1.094**；倒车 −0.376/−0.805；vy +0.404；**实验室楼梯 1.2 爬到平台 x=10.83**；flightB 0.4/0.8/1.2 → end −5.19/−3.12/−2.06；碎石 1.117、圆锥 up_min 0.985、旧石阶 up_min 0.963；v439 兜底同样可用 |
| `test_flip_chain` | **17 OK + 1 故意 PASSIVE**（18 项，与基线一致）；单/连续后空翻、侧空翻、多翻序列、翻后走均 OK |
| `test_stair_assist` | **53 OK / 0 FAIL**（统一迁移时曾 7 OK/46 FAIL）——楼梯对正/自动爬完、石阶、flush 全部恢复 |
| `test_gamepad_unit` / `test_v398_unit` | 通过 |
| smoke | `FACTORY_STAND` z=0.4516 up=1.0；`FLATWALK`；`BACKFLIP` 落定 FS up=0.9998；状态文案恢复原 kp200/kd4、v449 kp55/2 |

### 3.2 AnyMotion 独立脚本（长程）

`tests/test_anymotion_long.py`（P3，venv mujoco 3.2.3 + scene_323）：**ALL ANYMOTION STANDALONE LONG-HORIZON TESTS PASSED**

- 序列/按键/手柄逻辑：通过（数字+回车、a、z、r、n/p、f、s、R、R2 动作映射）。
- 4 clip × 2 轮（从 `--start 1.5 -0.5`）：8/8 strict；`anchor[0]=(1.5,-0.5)`；`anchor[i]=end[i-1]`（位置承接）；终点≠起点。
- 单动作 `#59 H2Q` ×5：5/5 strict；anchor x 逐次递增；**累积漂移 +0.96 m**（无任何复位）。
- **104 全序列**：`strict=104/104`、`tracked_to_end=104/104`；与官方 `official_skills.csv` **104/104 一致**；锚点逐 clip 承接；路径 ~50.2 m；终点 (+0.07,+0.03)（104 个位移近似相消，但每个 clip 均从上一终点起播、无回起点）。
- 窗口 smoke（`DISPLAY=:1`，clips 100,2）：DualSense 识别 ok；`#100` 锚点 (0,0) → 结束 (+0.03,0)；`#2` 锚点 (+0.03,0) → 结束 (−0.05,0)；播完留在终点、不回起点；窗口保持运行到超时。
- `--all --loop --duration 5 --headless`：5 s 到点停止，机器人留原地（−0.18,−0.01）。
- 说明：104 全序列最终位置接近起点是 104 个动作净位移近似相消的结果，**不是回起点**；单动作循环/中途长程会累积移动（见 `#59×5 +0.96 m`）。长程想持续移动可用 `--clips <有净位移的动作> --cycles N` 或 `--all --loop`。

## 4. 用法

```bash
# FSM（原配置；P3 线上 /home/robot/as2w_fsm，GUI 已切回）
./run.sh
./run.sh --headless --cmd 0.6,0,0 --script "FACTORY_STAND:0.5,FLATWALK:2,BACKFLIP:3,SIDEFLIP:3,FACTORY_STAND:3"

# AnyMotion 独立脚本（长程）
./run_anymotion.sh                              # 窗口 + 键盘/手柄
./run_anymotion.sh --all --loop                 # 104 全循环
./run_anymotion.sh --clips 100,2,103 --cycles 3
./run_anymotion.sh --all --cycles 10 --headless   # 长程 1040 clip
./run_anymotion.sh --all --headless --out /tmp/any.csv --compare eval/anymotion/official_skills.csv
./run_anymotion.sh --list
```

## 5. 回退 / 历史

- 统一迁移归档：分支 `unify-official-mjlab`（`fe1431b` 统一模型/Sim/AnyMotion/翻旋转重调；`4126963` 归档；远端已推送）；迁移证据 `eval/migration_20261216/`、`docs/global-unify-migrate-status-20261216.md`。
- 双合同基线：tag `baseline-dual-contract`（`f38ea78`；FSM 本体世界 + AnyMotion 双机器人同窗口）；`fe16cae` in-world AnyMotion。
- AnyMotion in-world 代码/测试（`AnyMotionWorld`、`test_anymotion_world.py`、`test_mimic_combo.py`）不在 `main`；在 `f38ea78` / `unify-official-mjlab` 分支历史中。
- 当前 `main`：FSM 原配置 + AnyMotion 独立脚本 + 冻结官方包 `official_mjlab/`+`dist/`（迁移前快照，SHA 校验不变）+ 迁移/拆分文档。

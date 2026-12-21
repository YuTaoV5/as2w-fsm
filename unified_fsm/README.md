# unified_fsm/ — 合一模型 FSM（F160 原生仿真环境独立版，SIM_ONLY）

> **2026-12-21 晚新建**。用户："既然你是做新的合一模型，直接按照 F160 的仿真环境资产重新做个新的 fsm 独立于老 fsm"。
> 本目录 = **新的独立 FSM**：环境资产、机器人、物理、世界、策略、入口、测试全部独立于老 `as2w_fsm.py` / 老 Y23 机器人 / 老世界 / 老 `f160_stair.py`；**不改老 FSM**（老 FSM 保留为 legacy）。
> F160 在其原生环境资产里的表现见 `../docs/f160-fsm-gap-analysis-20261221.md`（老 FSM 里效果差的根因：load 计数 bug + 1.25 ms Euler/pyramidal 物理不同 + 老世界 OOD）。**新 FSM 直接使用 F160 交付环境的同一套资产与合同**，不再"把 F160 塞进老 FSM"。

## 1. 独立性（本目录自带）

```
unified_fsm/
  unified_fsm.py            # 新 FSM 入口（状态机 + 键盘/终端输入 + viewer + headless/script）
  run.sh                    # 启动脚本（DISPLAY 自动探测；P3 venv python）
  env/
    robot.xml               # F160 交付包 sim/robot.xml（仅把 meshdir 改为 meshes）
    meshes/*.STL            # F160 交付包 sim/meshes（18 个 STL）
    harness_mj.py           # F160 交付包 sim/harness_mj.py（StrictRunner / ExpertPilot / 合同定义，原样）
    world.py                # 由 F160 robot.xml 生成本世界（同 harness scene_stairs_up 规则）
    world_f160.xml          # 生成好的世界（8 条 lane；由 world.py 可重建）
  models/f160_v453/         # F160 交付包策略与元数据：policy.onnx(SHA c7bb0577…ce22fb) / contract.json /
                            #   export.json / golden.json / identity.json / SHA256SUMS / README / SIM2REAL.md
  tests/
    test_unified_fsm.py     # 36 项测试（env/合同审计、parity、站/走/梯、键、静态审计、CLI）
    reference_f160_stair.py # 仅测试用的 golden 已验证参考实现（老 f160_stair.py 的副本；运行时**不导入**）
  eval/                     # 测试/运行日志与说明
```
- 运行时导入：stdlib + numpy + mujoco + onnxruntime + `env/harness_mj.py` + `env/world.py`；**不导入** `as2w_fsm` / `f160_stair` / 旧 `gamepad.py` / 旧世界/旧机器人（`test_static_audit` 断言 `sys.modules` 无 `as2w_fsm`/`f160_stair`，静态 AST 断言无旧 import）。
- 老 FSM 仍可照旧运行；两边互不依赖。F160 现在只在新 FSM 里作为"合一模型"使用。

## 2. 环境 = F160 交付合同（逐项同 harness）

| 项 | 值（本 FSM = F160 交付包） |
|---|---|
| 机器人 | `env/robot.xml`：**27.512 kg**（base 12.092；F160 版 inertial/质量/JT128 合并） |
| 物理 | **5 ms、implicitfast、elliptic、impratio 10**（每 20 ms 控制 4 子步） |
| 驱动 | 原生 affine PD：腿 kp55/kd2（±60/60/90/15）、轮 kd2（±15，ctrl ±12 rad/s） |
| 关节 | armature 0.01、frictionloss hips/thigh/calf 0.5 / foot 0.15、damping 0 |
| 轮碰撞 | **圆柱 r0.086 + STL mesh**（+ harness `_patch_robot` 加的 `{leg}_foot_mesh_col` mesh 碰撞） |
| 摩擦/接触 | base/legs μ0.35 solref 0.02；脚轮 μ1.0 solref 0.007；地形 μ1.0 solref 0.007、contype/conaff 1 |
| 地形 | **全部在 world body 0**（同 harness `scene_stairs_up`；轮-世界 `contact_scan()` 直接可用、无静态子树漏计） |
| 策略 | F160 v453（`v453_rlfix_l28_broad_s601` m160；342 obs/16 act；ONNX 内烘腿 EMA 0.6 + 轮 cap ±0.7558；摆腿软限位 load<5 N → thigh≤1.20/calf≥−2.65；腿 default+0.25a、轮 10a；30 拍零指令 settle） |
| 策略 SHA | `c7bb0577191692e352d6ef3a21c9a69ccd291ca2acc1cf1577c804dd83ce22fb`（启动校验） |
| 观测/动作 | 直接用 `harness_mj.ExpertPilot`（`stair_r1_cmd1` 合同）；`test_contract_parity` 对比 golden 已验证参考实现：80 拍 a/q_target/wheel **最大差 0.0** |

## 3. 世界：8 条 lane（`env/world.py` / `world_f160.xml`）

全部是 F160-native（地板/台阶 μ1.0、solref 0.007；台阶+平台满高 box；平台后接斜坡可走下去；无沙/泥/水/圆锥等老世界元素——干净 F160 测试世界）。

| 键 | lane | 起点 (x,y) | 台阶（riser cm） | tread | 宽 | 平台 | 斜坡 | 说明 |
|---|---|---|---|---|---|---|---|---|
| 1 | `native4` | (0.30, 0.0) | 4×16 | 0.30 | 1.6 | 3.0 | 1.5 | **默认**；F160 评测基础地形（4-step 16×30） |
| 2 | `native10` | (0.30, +4.0) | 10×16 | 0.30 | 1.6 | 3.0 | 2.0 | F160 评测 10-step |
| 3 | `lab` | (0.00, −3.0) | 17/15/15/13 | 0.30 | 1.2 | 0.4 | 3.0 | 老式 lab 尺寸（窄 1.2 m、不等高、短平台） |
| 4 | `long` | (−5.20, −6.0) | 9×15 | 0.30 | 1.6 | 0.8 | 2.0 | 长楼梯 |
| 5 | `flightB` | (−10.35, −10.4) | 6/12/18 | 0.30 | 1.6 | 0.8（gap 0.15） | 1.5 | 3 级不等高 + 15 cm gap |
| 6 | `flightC` | (−10.35, −8.2) | 8/16/24 | 0.30 | 1.6 | 0.8（gap 0.15） | 1.5 | 24 cm riser（> 训练最大 20 cm，OOD） |
| 7 | `wide` | (1.50, −12.6) | 5×16 | 0.70 | 2.0 | 0.8 | 2.0 | 宽踏面 |
| 9 | `flat` | (−6.00, 0.0) | （同 native4 但在 7.3 m 平地之后） | — | — | — | — | 平地直行/零杆/反向/横移/转向测试 |

重建：`python env/world.py`（只依赖 stdlib；从 `env/robot.xml` + `env/meshes` 生成 `env/world_f160.xml`）。

## 4. 状态机（无场景逻辑；纯按键/摇杆/本体姿态）

| 状态 | 含义 |
|---|---|
| **READY** | lane 重置后的初始态：**冻结在 F160 标准 reset 姿态**（H.DEFAULT_POS + RESET_Z，不推进物理）。等待多久都不改变初始状态 → 保证 F160 的 30 拍 settle 从与评测一致的 reset 姿态开始（实测：若先动态站一会儿再走，部分窄/硬梯会因起始姿态差异掉；READY 冻结解掉这个敏感性）。按 `v`/R3 或 `W` → F160WALK；`0` → PASSIVE；`R`/数字键 → READY。 |
| **F160WALK** | 从 READY 按 `v`/R3 或前推 W 进入；先 30 拍零指令 settle（0.6 s，合同）再走。`v`/R3 再按或 `8`/O → FACTORY_STAND；`0` → PASSIVE；`R`/数字键 → READY。 |
| **FACTORY_STAND** | 动态站定：H.DEFAULT_POS 保持（腿 kp200/kd4，轮 kd2）。走行中按 `8`/O 或 `v` 进入；在顶平台实测稳（up_min≥0.96、up_end≈1.0）。**从 FACTORY_STAND 不能直接再走**（F160 起始姿态敏感）——先按 `R`/lane 数字键回 READY 再 `v`/W。`0` → PASSIVE；lane 键/R → READY。 |
| **PASSIVE** | 零力矩阻尼（目标=当前关节角、轮 0）。F160WALK/FACTORY_STAND 中 upright<0.53 → 自动 PASSIVE（本体可观测保护）。无 GETUP 策略：R/lane 键 → READY。 |

**按键**（键入终端，无需回车；viewer 窗口会抢 WASD；鼠标拖=转视角）：

| 键 | 动作 |
|---|---|
| `W/S/A/D/Q/E` | stick vx +1.2/−0.8、vy ±0.4、wz ±0.8（F160 只取 **vx≥0** → F160 vx = stick_vx/1.2 × **0.45**；vy/wz 不送 F160；A/D/Q/E 无效但记录） |
| `space` | 松杆 = stick 0。**F160 零杆仍前移 ~0.47 m/s，不是停车！** 停按 `8`/O（站定）或 `0`（被动） |
| `v` / `R3` | READY→F160WALK；F160WALK→FACTORY_STAND；FACTORY_STAND/PASSIVE 下不启动 |
| `8` / `O` | F160WALK→FACTORY_STAND（顶/中途站定，动态保持默认姿态） |
| `0` | PASSIVE（零力矩） |
| `R` | 重置当前 lane → READY（冻结 reset 姿态） |
| `1..7, 9` | 选 lane 并重置到其起点 → READY：1=native4 2=native10 3=lab 4=long 5=flightB 6=flightC 7=wide 9=flat |
| 鼠标 | 左键拖=旋转视角 |

**F160 指令/行为**：航向保持只用**机身 yaw 相对进入瞬间 yaw**：`wz=clip(1.0*(heading_ref−yaw),±0.6)`（`--no-heading` 关）；满 W → F160 vx **0.45**（训练/合同楼梯速度域 0.30–0.45；`--fwd-max` 可改）。**零杆仍前移**；不能倒车/转向/横移；到顶/要停必须按 `8`（站定）或 `0`/R/数字键。

**无场景自动逻辑**（与老 FSM 同纪律）：无 approach 对正/居中、无楼梯/地形识别、无自动接管/自动停顶、无世界坐标门控。状态只由按键、摇杆、upright、时间决定；轮载用交付 `contact_scan()`（轮 vs world body 0）。lane 数字键/`R` 是**用户显式选择起点**的重置预设（teleport/reset），不是自动对正/识别；`step()` 控制 tick 不读任何 x/y/楼梯表/`lane_top`（`test_static_audit` AST 断言；`root_xyz` 只出现在 `telemetry()` 与 viewer 相机跟随）。

## 5. 实测（P3；`tests/test_unified_fsm.py` **36 OK / 0 FAIL**；日志 `eval/test_unified_fsm.log`）

- env/合同审计：27.512 kg；5 ms implicitfast/elliptic/impratio10；armature .01、frictionloss .5/.15；圆柱+mesh 轮；地形全在 body 0（59 geoms）；μ/solref 逐项符合；PD 腿 kp55/kd2、轮 kd2 ±15/±12；轮载合计 305 N（~体重 270 N，动态）。
- 合同 parity：新 FSM 的 `ExpertPilot` vs golden 已验证参考实现 80 拍 **a / q_target / wheel 最大差 0.0**。
- READY 冻结 2 s：drift 0.0；FACTORY_STAND 动态保持 2 s：up_min .999、drift .074 m。
- **F160 键 v + 满 W(0.45) → 到顶按 8**（READY 起始；`F160WALK` 段时长含 0.6 s settle；括号为 top 时刻）：
  | lane | 结果（FS 站定） |
  |---|---|
  | native4 | end (2.78, 0.03, 1.10) up_min .89（top 4.1 s） |
  | native10 | end (4.58, 4.24, 2.06) up_min .89（top 6.1 s） |
  | lab yaw 0 | end (2.55, −2.99, 1.04) up_min .89（top 4.1 s） |
  | lab yaw +10° | end (2.35, −2.64, 1.06) up_min .88（top 4.0 s，drive 4.2 s） |
  | lab yaw −10° | end (2.43, −3.19, 1.05) up_min .91（top 4.2 s，drive 4.4 s） |
  | wide yaw 0 | end (5.88, −12.37, 1.26) up_min .92（top 8.6 s） |
  | wide yaw +10° | end (5.87, −12.13, 1.26) up_min .90（drive 9.0 s） |
  | long yaw 0 | end (−1.21, −5.74, 1.81) up_min .90（top 5.9 s） |
  | flightB | end (−8.73, −10.63, 0.68) up_min .86，up_end .96（top 4.1 s） |
  | flightC | end (−7.90, −8.39, 0.94) up_min .86（top 4.2 s） |
  - **按 8 的时机**（从 READY、满 W；比 top 晚 0.1–0.4 s 较稳；拖太久会走上平台后的斜坡并可能掉；太早会踩边掉）：native4 4.3–4.7 s；native10 6.1–6.5 s；lab yaw0 4.2–4.6 s（yaw+10 4.1–4.4；yaw−10 4.2–4.6）；wide 8.7–9.1 s；long 6.0–6.5 s；flightB 4.3–4.7 s；flightC 4.4–4.7 s。**没有自动停顶**——按 8 是人的动作。
- F160 平地（lane flat）：W 2.5 s → dx +1.25 m、dy .01、up_min 1.00；零杆 2.5 s → 仍 +1.13 m（~0.47 m/s）；反向 stick → +0.88 m（钳 0，不倒）；wz .8 → dyaw −0.03 rad（无转向）；vy .4 → dy 0；space 后仍 +0.49 m/s 前移。
- 键：lane 3 → READY at lab；W→WALK、8→STAND、0→PASSIVE、R→READY；v 切换 READY→WALK→STAND，STAND 下 v 不启动；tilt 75° → PASSIVE → R→READY。
- 静态审计：无禁止场景/自动标识符；无旧 import；控制 tick 无世界坐标/lane 表读取；`root_xyz` 只在 telemetry/main。
- CLI：`--headless --lane native4 --script "F160WALK:4.4,FACTORY_STAND:2.6" --cmd 1.2,0,0` → rc 0，end (2.78,0.03,1.10) FS，up_min .999。

## 6. 限制 / 未做（如实）

- **只有 1 个合一模型 F160**（模型注册思路保留；按键选择结构在；没有旧 v449——v449 是旧 Y23 机器人/旧物理/旧世界合同，不在 F160 原生环境里运行；要 v449 用老 FSM）。
- F160：不能倒车/转向/横移/零杆停车；零杆前移 ~0.47 m/s；到顶必须按 8/0/R；`jam_brake` 未实现；速度不跟踪；**起步姿态敏感** → 所以用 READY 冻结 reset 姿态（等待安全）、STAND 后必须先 R/lane 键回 READY 再走；**按 8 时机需人掌握**（见上表）；flightB/C 平台 0.8 m 窄/24 cm OOD，按 8 窗口较窄。
- 无 GETUP（F160 环境没有起身策略）；PASSIVE 后只能 R/lane 重置（或重开）。
- 世界只有台阶/平台/斜坡 + 平地（无沙/泥/水/圆锥/旧石阶；没有老 FSM 的空翻/特技/AnyMotion/手柄/日志 CSV/相机跟随之外的功能）。**键鼠 + viewer 终端输入；无 gamepad**；无 motion CSV 日志。
- lane 键 = 显式 teleport 重置（用户选起点），不是自动对正；无自动场景识别/自动切换/自动停顶；`step()` 不读世界 x/y（静态审计）。
- **SIM_ONLY；未上真机、未改 CPRO、未改老 FSM**。F160 交付包 `hardware_enabled=false / motion_gate=CLOSED`。
- 老 FSM（`../as2w_fsm.py`）保持原样为 legacy（含其 v449 与老 FSM 里的 F160 实验）；本 FSM 不依赖它。

## 7. 运行 / 复跑（P3：`/home/robot/unified_fsm`，已部署）

```bash
cd /home/robot/unified_fsm
./run.sh                                   # GUI（自动 DISPLAY=:1；终端键入按键；viewer 窗口）
./run.sh --lane native4                    # 指定起始 lane
./run.sh --list-lanes
./run.sh --headless --lane native4 --script "F160WALK:4.4,FACTORY_STAND:2.6" --cmd 1.2,0,0
./run.sh --headless --lane lab --script "F160WALK:4.4,FACTORY_STAND:2.6" --cmd 1.2,0,0
./run.sh --headless --lane lab --yaw 10 --script "F160WALK:4.2,FACTORY_STAND:2.6" --cmd 1.2,0,0   # lab 偏航 +10°
./run.sh --headless --lane lab --yaw -10 --script "F160WALK:4.4,FACTORY_STAND:2.6" --cmd 1.2,0,0
python tests/test_unified_fsm.py           # 36 OK / 0 FAIL
python env/world.py                        # 重建 world_f160.xml
```
GUI 按键流程：`3`（lab）→ `v` 或 `W`（F160 开始，先 settle 0.6 s）→ 按住 W 上楼 → 到顶按 `8`（站定）→ 按 `1/2/3...` 换 lane 或 `R` 重来。`q` 等转向键对 F160 无效；`space` 只松杆不停车。
CLI 额外：`--yaw`（lane 起点偏航，度）、`--fwd-max 0.45`（默认，合同域）、`--no-heading`、`--stand-kp/kd`、`--policy`、`--world`、`--seconds`（无 script 的 headless 时长）。

## 8. 来源 / 关联

- 环境/策略来源：`04-部署/交付包/AS2W-v453-F160-SIM_ONLY-r1/`（`sim/robot.xml`、`sim/meshes/`、`sim/harness_mj.py`、`policy.onnx`、`contract.json`、`export.json`、`golden.json`、`SHA256SUMS`）。`robot.xml` 仅把绝对 `meshdir` 改为 `meshes`；`harness_mj.py` 原样；policy SHA 未变。
- 老 FSM 里 F160 效果差的根因/诊断/修复：`../docs/f160-fsm-gap-analysis-20261221.md`（load 计数漏静态体、plant 不同 5ms/implicitfast/elliptic/impratio10 vs 1.25ms Euler、几何 OOD）；老 FSM 的关键切换：`../docs/unified-models-key-switch-20261221.md`。
- 老 FSM 的 F160 代码/自动接管历史：`../as2w_fsm.py`、`../f160_stair.py`（本 FSM 运行时不用；仅 `tests/reference_f160_stair.py` 作 parity 参考）。

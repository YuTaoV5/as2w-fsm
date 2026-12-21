# 新独立 FSM：F160 原生仿真环境版（2026-12-21 晚，SIM_ONLY）

> 用户："这样，既然你是做新的合一模型，直接按照 F160 的仿真环境资产重新做个新的 fsm 独立于老 fsm"。

## 做了什么

- **新建 `unified_fsm/`**（独立入口/脚本/环境/模型/世界/测试/日志；不导入老 `as2w_fsm.py`、老 Y23 机器人、老世界、老 `f160_stair.py`；**老 FSM 未改**，保留为 legacy）。
- 环境 = **F160 交付包原资产**：`env/robot.xml`（27.512 kg，F160 版 inertial/质量/JT128）、`env/meshes/`（18 STL）、`env/harness_mj.py`（原样：`StrictRunner`/`ExpertPilot`/`stair_r1_cmd1` 合同）、`models/f160_v453/`（policy.onnx SHA `c7bb0577…ce22fb`、contract、export、golden、SHA256SUMS）。
- 物理 = F160 合同：**5 ms implicitfast/elliptic/impratio10**、原生 affine PD（腿 kp55/kd2、轮 kd2 ±15 ctrl ±12）、armature .01、frictionloss .5/.15、**圆柱+STL mesh 轮**、base/legs μ.35/solref .02、脚 μ1.0/solref .007；世界 `env/world_f160.xml`（`env/world.py` 从 robot.xml 生成）：地板/台阶/平台 μ1.0 solref .007、**全部地形在 world body 0**（同 harness `scene_stairs_up`；轮-世界 `contact_scan()` 不再漏静态体）。
- 世界 8 lanes（`1..7,9` 显式选起点）：`native4`（默认，4×16×30 w1.6 平台3.0）、`native10`、`lab`（17/15/15/13 w1.2 平台0.4）、`long`（9×15/30）、`flightB`（6/12/18 gap .15）、`flightC`（8/16/24 gap .15）、`wide`（5×16 tread .70 w2.0）、`flat`（平地）。平台后接斜坡可走下去；无老世界沙泥圆锥等。
- 状态机（无场景/自动逻辑）：**READY**（lane 重置后冻结在 F160 reset 姿态，等待不改变初始状态）→ `v`/R3 或 W → **F160WALK**（30 拍零指令 settle 0.6 s；满 W→F160 vx 0.45；机身 yaw 航向保持 `wz=clip(1.0*(entry_yaw−yaw),±0.6)`；vy/wz 不送 F160）→ 到顶按 **8/O** → **FACTORY_STAND**（动态保持 DEFAULT_POS，kp200/kd4；平台实测稳）→ 要再走先按 **R/lane 键回 READY**；**0** → PASSIVE（upright<0.53 自动）；无 GETUP。`space`=松杆不停车（F160 零杆仍前移 ~0.47 m/s）；不能倒车/转向/横移。
- 为什么 READY 冻结：F160 对起始姿态敏感；实测若在动态 STAND 等待 0.5–1 s 再走，part of 窄/硬梯（flightB/C、lab+10 等）会掉；READY 不推进物理、保持与评测相同的 reset 姿态 → 等待安全、重复可复现（同时修了 `reset_lane` 里 MjData ctrl/qacc_warmstart 残留导致的顺序依赖：复用 FSM 连跑 flightB/C 曾掉，清零后一致）。
- 静态审计（AST）：控制 tick `step()` 不读世界坐标/`LANES`/`lane_top`/`root_xyz`；`root_xyz` 只在 `telemetry()`/viewer；无 `as2w_fsm`/`f160_stair` import；lane 预设只在显式重置 `reset_lane` 使用（用户选起点，不是自动对正/识别）。

## 结果（P3；`unified_fsm/tests/test_unified_fsm.py` **36 OK / 0 FAIL**）

- env/合同审计全过（27.512 kg；5 ms implicitfast/elliptic/impratio10；armature/frictionloss/圆柱+mesh/μ/solref/地形 body 0；PD 55/2、轮 2 ±15/±12；轮载合计 ~305 N）；**contract parity vs golden 已验证参考：80 拍 a/q_target/wheel 最大差 0.0**。
- READY 冻结 2 s：drift 0；STAND 保持 2 s：up_min .999。
- **F160 v+W(0.45)→8**（F160WALK 段含 0.6 s settle）：native4 end (2.78,0.03,1.10) up_min .89；native10 (4.58,4.24,2.06)；lab yaw0 (2.55,−2.99,1.04)；lab +10 (2.35,−2.64,1.06) / −10 (2.43,−3.19,1.05)；wide (5.88,−12.37,1.26) / +10 (5.87,−12.13,1.26)；long (−1.21,−5.74,1.81)；flightB (−8.73,−10.63,0.68)；flightC (−7.90,−8.39,0.94)；全部 FS 站定（up_end .96–1.00）。
- 按 8 时机（READY+满 W）：native4 4.3–4.7 s；native10 6.1–6.5；lab 0° 4.2–4.6（+10 4.1–4.4；−10 4.2–4.6）；wide 8.7–9.1；long 6.0–6.5；flightB 4.3–4.7；flightC 4.4–4.7。太早踩边、太晚走斜坡可能掉；**无自动停顶**。
- flat：W 2.5 s dx +1.25 m；零杆 2.5 s +1.13 m（不停）；反向 +0.88 m（钳 0 不倒）；wz/vy 无效；space 后 +0.49 m/s。
- 键：lane 3→READY lab；W→WALK、8→STAND、0→PASSIVE、R→READY；v READY→WALK→STAND，STAND 下 v 不启动；tilt 75°→PASSIVE→R→READY；CLI headless `F160WALK:4.4,FACTORY_STAND:2.6` → FS (2.78,0.03,1.10)。
- P3 部署 `/home/robot/unified_fsm`；GUI 重启（新 FSM，见 `unified_fsm/eval/p3_gui_unified.log`）；GitHub `main` + tag `unified-fsm-f160-native-20261221`。

## 边界 / 未做

- 仅 1 个合一模型 F160（没有 v449：v449 属老 Y23 机器人/老物理/老世界合同，留在老 FSM）。
- F160 不能倒车/转向/横移/零杆停车；无 GETUP（PASSIVE 后 R/lane 重置）；`jam_brake` 未实现；速度不跟踪；起步姿态敏感→READY 冻结、STAND 后需 R/lane 才能再走；flightB/C 窄/OOD，按 8 窗口较窄。
- 无 gamepad、无动作 CSV 日志、无空翻/特技/AnyMotion/沙泥圆锥/老石阶；世界只有台阶+平台+斜坡+平地；键盘+viewer。
- 老 FSM 未改（legacy）；旧 `docs/unified-models-key-switch-20261221.md`、`docs/f160-fsm-gap-analysis-20261221.md` 记录老 FSM 阶段；本新 FSM 以 `unified_fsm/README.md` 为准。
- **SIM_ONLY；未上真机/CPRO**。

# v453 F160 上楼策略 —— 来源与接入说明（SIM_ONLY）

- 交付包来源：`X:/Items/as2w-ultra/04-部署/交付包/AS2W-v453-F160-SIM_ONLY-r1/`（2026-12-18 交付；P3 同步 `/home/robot/AS2W-Agent-1218/handoff-F160-r1/`）。
- 身份：`v453_rlfix_l28_broad_s601` 第 160 次更新；`policy.onnx` SHA256 `c7bb0577191692e352d6ef3a21c9a69ccd291ca2acc1cf1577c804dd83ce22fb`；PT `model_160.pt` SHA256 `866fc62d…`（PT 未随 FSM 仓库提交，留在交付包/交接目录，仅追溯）。
- 本目录保留：`policy.onnx`（推理唯一权重）、`export.json`、`contract.json`、`identity.json`、`golden.json`（120 帧标准对拍）、`README.md`、`SIM2REAL.md`、`train_config.json`、`train.sh.txt`、`clip.txt`、`SHA256SUMS`。原 `SHA256SUMS` 里其余文件（PT、sim/、evidence/ 等）仍在交付包中。
- **SIM_ONLY**：交付合同 `motion_gate=CLOSED`、`hardware_enabled=false`；未做原 13 门、双引擎验收与真机部署验证，**禁止直接上机**。
- **已声明偏差（如实）**：
  * 训练开 `jam_brake=1`（fxy=50 N、spin=2.5 rad/s），交付 MuJoCo 评测 `sim_jam_brake=false`；FSM 接入同样**未实现 jam_brake**（与交付评测口径一致，非训练完整口径）。
  * 摆腿分类：训练用接触模长 ≤5 N；仿真用轮-世界法向力之和 <5 N（与交付 `harness_mj`/`offline.py` 一致）。
  * 速度跟踪：训练/评测已显示十级梯下发 vx=0.30 时实际水平速度中位数约 0.62 m/s、轮目标饱和率中位数 100%；本 FSM 实测（FSM 世界，1.25 ms Euler 物理）lab 1.2 m 上 vx_med≈0.53–0.66、long 9 级≈0.69–0.79，轮饱和 78–93%。**命令不可当限速**。
  * 观察/动作/增益合同：342 obs（6×57，最新在前，上拍动作=摆腿限制后的最终应用动作）、16 act（图内已烘腿 EMA 0.6 + 轮 cap ±0.7558）；腿 kp55/kd2、轮 kp0/kd2、effort 60/60/90/15、腿 target=default+0.25a、轮 target=10a rad/s；30 拍零指令 settle；外部航向保持 `wz=clip(1.0*(axis-yaw), ±0.6)`。
- **FSM 接入（2026-12-21 晚，现行）**：`as2w_fsm.py` 的 `F160WALK` 状态（`F160Walk`）——**按键 `v` / 手柄 `R3` 进入的第二个「合一模型」**，直接与 v449（`2` / `□`）按键切换；**不含任何场景/楼梯识别、approach 对正/居中、自动接管、自动停顶、世界坐标门控**。只使用本体可观测：IMU、关节 q/dq、轮-世界接触法向力（摆腿限制）、stick、时间、进入模型瞬间 yaw（航向保持参考）。合同同前（342 obs / 16 act、30 拍零指令 settle、kp55/kd2、摆腿限制、腿 default+0.25a、轮 10a）；指令只取 stick vx≥0 映射到 F160 vx 0..0.45（满 W=0.45）、vy/wz 不送 F160、航向保持 `wz=clip(1.0*(entry_yaw−yaw),±0.6)`（`--no-f160-heading-hold` 可关）。**能力边界（FSM 世界实测）**：键 v + W 从对正静止起可上 lab / wide / long / flightB（到顶按 8 站定，实测稳）；**flightC 起点/姿态敏感、不可靠**；平地只前向（零杆仍前移 ~0.47 m/s、不能倒车/转向/横移）；不是 v449 替代；用户对齐/定位用 v449 或自行摆正。**2026-12-21 晚二次诊断/修复**：`_wheel_loads` 改为统计轮 vs 所有非机器人地形体（修掉漏静态楼梯体的 bug）；F160WALK 默认 F160 物理合同档（5 ms implicitfast/elliptic/impratio10，离开恢复 FSM 1.25 ms；`--f160-plant fsm` 对照；只切 model.opt，不改机器人）；满 W→F160 vx 0.60（评测扫速 0.30–0.65 内、高于训练楼梯 0.30–0.45）。修复后 `test_unified_models.py` 24 OK/0 FAIL；键 v+W+8 可上 lab（0/±10°）/wide（0/+10°）/long（0/+10°）/flightB/flightC（flightC 时机敏感 5.8–7.0 s）；long yaw−10° 仍弱；trot 恢复；详见 `docs/f160-fsm-gap-analysis-20261221.md`、`eval/unified_models_20261221/`。
旧 2026-12-21 早先的自动接管（`F160STAIR`/approach/停顶）已按用户"严格不允许非本体可观测"要求全部删除；详见 `docs/unified-models-key-switch-20261221.md`、`eval/unified_models_20261221/`。
- 复跑：`python tests/test_f160_stair.py`（120 帧对拍 + FSM 世界端到端）；`python tests/probe_new_stairs.py`、`tests/test_stair_assist.py`。证据：`eval/f160_stair_20261221/`。

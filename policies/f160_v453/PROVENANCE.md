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
- **FSM 接入（2026-12-21）**：`as2w_fsm.py` 新增 `F160STAIR` 状态；**仅上行**，只自动接管 FSM 世界实测通过的梯段：`lab`（1.2 m 宽、17/15/15/13 cm 非均匀——FSM 世界专测通过）、`wide`（0.70 m 踏面 ×2.0 m 宽）、`long`（9×0.15 m、0.30 m 踏面）。`flightB`（6/12/18 cm + 空隙 + 0.8 m 平台）用 F160 实测**不稳**（横向漂移到平台边、交接姿态敏感；v449 4/4 通过）→ **留 v449**；`flightC`（24 cm 踢面 > 训练最大 20 cm）与旧石阶（30 cm）继续 v449。平地/转向/下行/停启仍由 v449 或 FACTORY_STAND 完成；F160 不是 v449 替代；SIM_ONLY，未上真机。测试/接入细节见 `docs/f160-stair-20261221.md`、`eval/f160_stair_20261221/`。
- 复跑：`python tests/test_f160_stair.py`（120 帧对拍 + FSM 世界端到端）；`python tests/probe_new_stairs.py`、`tests/test_stair_assist.py`。证据：`eval/f160_stair_20261221/`。

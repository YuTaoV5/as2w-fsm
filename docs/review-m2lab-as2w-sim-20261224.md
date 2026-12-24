# 对 M2Lab-Robotics/as2w-sim 的审查（2026-12-24）

来源：<https://github.com/M2Lab-Robotics/as2w-sim>，clone `3a4612e1ed19e79b7308bc82709689ff76a43173`（2026-12-23 13:04 +0800，单 commit，作者 LSH258）。
本地副本：`_workbench-temp/as2w-sim-github`；P3 审查副本：`/home/robot/_review_as2w_sim`（含 2 处 review patch + W2 bundle；未改本仓库 FSM/权重）。

## 是什么

独立 AS2W Sim2Sim 工具包（无 Isaac Lab / loco_rl 依赖）：内置 AS2W 模型资源（`as2w_model/`：real/sim URDF、`as2w.xml`、flat plane + rough `scene_terrain.xml`、STL）；`.pt → policy.onnx + policy.yaml + policy.json` 导出（单帧 MLP / 6 帧 HistoryActor / RoughActorCritic；ONNX 与 PyTorch 数值比对）；MuJoCo 交互/headless 回放（键盘遥控、推力）；多工况 `verify`（standing/forward/reverse/lateral/turning）与 `check`。

## 实测（P3，venv `/home/robot/venvs/mujoco`）

- `python sim2sim.py check`：资产检查通过（18 STL、16 关节）；passive 0.5 s 通过（但 `base_z=0.090 m`，实际是趴地；check 不把它判失败）。
- `pytest tests -q`（临时安装 pytest 到 `/tmp/pytestpkg`）：**26 passed**（3.7 s；含 exporter/history/verify/CLI 端到端）。
- 默认 `as2w.yaml` ⇒ **as2w-flat-57-v1**：57 obs 无历史；关节序 `FR,FL,RR,RL`；default `0/0.7/-1.4`；action scale hip `.125`、腿 `.25`、wheel `5`；腿 **kp50/kd1**、轮 **kp0/kd0.5**；torque 60/60/90/15；cmd×[1,1,1]；clip ±4；filter 5/15 Hz；机器人 **26.000 kg**（18 inertial mass 求和）。
  → 这是 **as2w 主仓库/旧 AS2W 基线**，**不是**我们当前 F160/K1012/W2：F160 27.512 kg、default `-0.15/0.6/-1.2`、腿 55/2、轮 kd2、cmd×[2,2,.25]、腿全 .25、wheel 10、alpha 1.0、clip 100、342=6×57 history。**默认合同不可直接验 C2_50/soup75/v454。** README 的“与 as2w 实机部署 100% 一致”指该主仓库基线，不是本仓库 FSM/W2 合同。
- `verify` 默认 5 工况：仅 45°/0.20 m + finite；速度跟踪只报告不判定；无楼梯/旧地形/top-out/stand/heading law；`check` passive 可把趴地当通过。**不能当验收门**。

## 与我们的兼容性（关键）

出厂状态下 **不能**跑我们的 W2/F160 模型，原因 3 个：

1. `runtime.PolicyRuntime` 的 ONNX 形状检查写死 `[1,N]`；我们的 W2 ONNX 是 `['batch',342]` → 直接拒绝（`Expected an ONNX policy [1,342] -> [1,16]`）。需放宽 batch 维（2 行）。
2. `PolicyRuntime`/`load_config` 默认 57 无历史；342 历史要靠 `policy.json` 里 `history_frames=6` + 基础 57 config（`config.py` 报错文案“Only the local 57-input no-history contract is supported”易误解；`history_frames` 来自 metadata）。HIMLoco 路径（342，cmd-first 顺序）与 W2 的 gyro-first 顺序不同，**不能直接套**。
3. `mujoco_runner` 用 `qfrc_applied` 外算 PD 力矩，假定模型是 `<motor>`/无源执行器（`as2w.xml` 如此）；我们的 `world_f160.xml` 用 `<position>` 执行器，若不把 XML 执行器增益清零，会双重控制 → 实测 .3 只 vx .20、1.2 直接摔（tilt 78°）。

**打补丁后可作独立 MuJoCo 复核器**（review copy）：① 接受动态 batch；② 清零 F160 world 的 position actuator 增益；③ 自定义 W2 合同 `policy.yaml/json`（joint order FL/FR/RL/RR；default F160；cmd×[2,2,.25]；腿 55/2、轮 kd2；action .25 / wheel 10；clip ±100；filter 1e9→alpha≈1；dt .005/decim 4；initial pose；metadata history 6）。用 C2_50 在 **我们的 `world_f160.xml`** 上实测：
- flat .3 3 s：dx **.932 m**，mean vx **.315**，max tilt .60°（FSM 自己：.95/.32）→ 基本一致；
- flat 1.2 3 s：dx **1.773 m**，mean vx **.614**，max tilt 4.4°（FSM：1.77/.61）→ 一致；
- lab（initial −0.3,−3.0, z .45593；无 heading hold，1.2×4.7 s）：base_z **.981 m**、dx **+3.02 m**、max tilt 24.96°、fell=false（基本到平台；无 top-out/stand 自动）；
- 默认 `verify` 5 工况（.5/−.5/.3/.6）全 PASS（45°/0.20 限；forward tilt 4.6°）。
⇒ 说明其 runner 逻辑可复现我们 FSM 的 C2_50 平地/上梯结果；但**需要自定义合同+补丁**，且缺 heading hold/lane/top-out/stand/旧石阶，只能作**第三套独立复核（flat/rough 及可接我们 world）**，不能替代 W2 门/FSM 验收。

## 风险 / 缺口

- 无顶层 LICENSE（只有 rl_sar/robot_lab/rsl_rl 三个上游协议）；自有代码许可未声明 → 复用/再分发前需确认。
- 无 release、无权重（checkpoints/exports 为空）；单 commit；无 CI 配置；`hardware_verified: false`；没有实机验证。
- `verify` 门限松（45°/0.20 m）；`check` passive 不判跌；`tracking_err` 不参与判定；`max_contacts` 只是计数。
- 无可视化视频/力矩叠加/日志 CSV；无旧 FSM 的多 lane 地形；rough 场景与我们的 legacy terrain 不同；机器人 26 kg（旧基线）与 F160 27.512 kg 不同。
- 历史/动作细节：`PolicyRuntime` 的 first-frame 复制、raw action 回填、per-term clip ±100 与 W2 合同一致（在其 57 配置下）；但 filter 有 EMA（默认 5/15 Hz），W2 要 alpha=1.0 只能用极大 cutoff 近似；HIMLoco 路径字段顺序不同。

## 建议

1. **当作参考/工具，不作验收**：值得借鉴 `policy.yaml/json` 自描述（contract、config_sha256、policy_sha256、checkpoint_sha256、history metadata）与 `check/verify` 的资产/CLI 组织；可考虑给我们的 C2_50/soup75/v454 bundle 加类似 metadata。
2. **可选的第三套独立复核**：在 review fork 里保留上述 2 个补丁 + W2 bundle（用我们的 `world_f160.xml`），用于 flat/rough/任意初位姿的独立 MuJoCo 复核、回归比较；不进入 W2.1 门，不改 FSM 默认。
3. **不要**用其默认 `as2w.yaml`（57/旧 26 kg 合同）判断/验收 F160/K1012/W2；不要把它 `verify` 默认工况当 W2 严格门；不要引用其“100% 一致”来替代我们的 actual_runtime_flags/合同对拍。
4. 若要正式复用：fork + pin `3a4612e`、先确认许可，再补 W2 合同配置/测试（需与 FSM 平地对拍 .3/.6/1.2 一致）、并明确“旧 26kg 模型/rough 场景”只能算额外压力测试。

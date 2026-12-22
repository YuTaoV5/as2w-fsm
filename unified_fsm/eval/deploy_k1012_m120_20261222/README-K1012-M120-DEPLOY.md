# K1012 m120 合一模型 · x86 部署草稿树（DRY_RUN_ONLY）

> **源包 `SIM_ONLY`，本树只是 x86 离线构建/审计/parity 草稿；`motion_gate=CLOSED`，
> `hardware_enabled=false`，没有 `actual_runtime_flags`，没有 CPRO 构建或 dry-run，不能申请运动。**
> 依据 `AS2W-K1012-m120-Unified-SIM_ONLY-r1`；未改动该源包或其任何哈希。

## 1. 新 peer（不改 Y22 / stair20 / 其他策略分支）

- `CMakeLists.txt`：追加独立 `option(AS2W_K1012_M120 ... OFF)` → `add_subdirectory(.../k1012_m120)`。
- `deploy/robots/as2w/k1012_m120/k1012_m120_controller.{hpp,cpp}`：v454r2 V449Pilot 包装的 C++ 端口。
- `deploy/robots/as2w/k1012_m120/k1012_m120_replay.cpp`：独立 oracle tape 的数值/合同回放。
- `deploy/robots/as2w/k1012_m120/CMakeLists.txt`：库、replay、publish、两条 CTest。
- `deploy/robots/as2w/common/as2w_publish.cpp`：只新增 `AS2W_POLICY_K1012_M120` / `AS2W_K1012_M120_CANDIDATE`
  分支、摇杆映射、审计和 60 s 草稿兜底；Y22 等原分支逻辑保留。
- `models/k1012_m120/`：`policy.onnx`（源 v454r2 原字节）、`deploy.yaml`、oracle `parity_tape.csv`、
  `tape_meta.json`、`provider_reference/`（原始 r1 包完整快照）。
- `tools/make_k1012_m120_parity_tape.py`：独立 Python oracle，生成 5 场景 378 行 C++ tape。

Y22 草稿自身原有控制器和模型仍保留用于追溯，本包不将其作为本次交付目标。

## 2. 模型与 wrapper 合同

- 模型 SHA256 `f4e580e7f91d2120b90413b4ac7c8f99e819cfb02bb372f9482e44a72c8571c2`；
  输入 `obs[1,342]` + `memory[1,4]` → `action[1,16]` + `next_memory[1,4]`，float32，50 Hz。
- `obs` = 六帧最新在前，每帧 57：`gyro*.25(3) | projected_gravity(3) | shaped_vx/vy/wz(3) |
  (q-q_default)(16, wheel q slots forced 0) | dq*.05(16, wheel dq KEPT) |
  last_raw_onnx_action(16)`。首帧复制六次，所有历史/上次动作/整形指令/记忆初始为零。
- `memory` = 初值 `[0,0,0,0]`；每拍回填 ONNX `next_memory` 原样，不在 C++ 检查 scene/重采 flag/清零历史。
- `action`：保持源 `unified_fsm.py::V449Pilot` 包装，先 `raw * [0.5,1,1]*4 + [0.5]*4`，再整体 clip ±100。
  `last_raw_action`/反馈给下一帧的是乘 ratio 之前的 ONNX 输出。
  腿 `q_target = Defaults + 0.25*scaled`（有效 raw hip .125，thigh/calf .25）；轮 `dq_target=10*scaled`（有效 raw 5）。
  不调用 native `reference/policy.onnx` 的单位转换，不能把两层缩放重复套用。
- 腿 `kp55/kd2`；轮 `kp0/kd1` —— **v449-FSM wrapper 诊断 kd1；K1012 原生上楼训练 kd2 未对齐**。
- 指令：`vx[-0.8,+1.2], vy±0.4, wz±0.8`，accel `(4,3,6)` / decel `(5,3,6)`，
  `fall_gravity_z=-0.53`，sensor age ≤50 ms，remote timeout 200 ms metadata。
- **不按路由 flag/地形增加自动减速；保留源 m120 原始能力。**

## 3. P3 x86 复现

```bash
cd /home/robot/as2w-k1012-m120-20261222
cmake -S tree -B build-k1012_m120 -DCMAKE_BUILD_TYPE=Release -DAS2W_K1012_M120=ON \
  -DBUILD_TESTING=ON -DONNXRUNTIME_ROOT=/tmp/ort -DCMAKE_PREFIX_PATH=/tmp/sdk2_install
cmake --build build-k1012_m120 --parallel 8
ctest --test-dir build-k1012_m120 -R k1012_m120 --output-on-failure
cd tree
../build-k1012_m120/deploy/robots/as2w/k1012_m120/as2w_k1012_m120_publish \
  models/k1012_m120/deploy.yaml config/unitree58_measured.map \
  --stand t2 --zero-b-trial \
  --stand-trajectory models/factorystand/stand_trajectory_official.csv \
  --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0 --offline-audit
../build-k1012_m120/deploy/robots/as2w/k1012_m120/as2w_k1012_m120_replay \
  models/k1012_m120/deploy.yaml config/unitree58_measured.map models/k1012_m120/parity_tape.csv
```

审计需见 `HIP FRAME: map hip sign=1`、`FACTORY-STAND DIRECT AUDIT PASS`、
`AS2W_K1012_M120 AUDIT PASS`、`AUDIT PASS`。本例用 canonical map
`config/unitree58_measured.map` SHA256 `f33fcae4…cde598c`（已移除树内
`config/archive/...hipsign_neg1...` 历史副本，避免被误用；原归档在只读权威库仍在）。
本树不使用参考模板默认的 r152 排序 map 做 audit。

### parity 数值预算

- 独立 Python oracle 用真实 `policy.onnx`，不调用 C++；在 Windows Python 3.13/numpy 2.4.2/ORT 1.32.0
  生成 tape。P3 C++ 链接 `/tmp/ort` 的 ORT 1.23.2。跨 ORT 版本/后端有 ULP 级差异。
- 378 帧/5 场景，未跳过帧。`flat_zero`、`flat_envelope`（非对称包线/加减速/横移转向/弯角）记忆从 0；
  `down_timer_seed` 用负 timer -25 至回 0；`up_route_seed` / `up_route_varied` 由 oracle 注入正记忆
  seed 40 / [59,16,0,0]，让 m120 分支、冷却/退出及原样回填都被数值回放覆盖。
- 观测阈值 1e-5；raw action 1e-5；scaled/leg 1e-5；memory 1e-5；wrapper/postprocess 公式 1e-6；
  wheel dq 端到端阈值 5e-5（wrapper 对有效 raw 放大 5×，原始 action 1e-5 预算映射到 5e-5；
  不是把 C++ 公式偏差放宽到 5e-5，公式偏差单独 ≤1e-6）。
- parity 是端口/包装一致性，不是新的闭环运动验收。正记忆是 seeded oracle 状态；没有把合成 tape
  当作全场景自动路由成功或实机能力证明。源 `audit_full_m120.json` 等旧证据原样保存在
  `models/k1012_m120/provider_reference/`，未重写其结论。

## 4. 门禁和未完成项

源包 README 记载：满杆 1.2 完整 FSM 仿真 9/18 登顶、long 0/6；外部降至 0.32 的 16/18 不是默认能力。
未验收高速上楼、左右对称、停车恢复、完整下楼梯新能力；包装诊断轮 kd1 与上楼训练 kd2 的区别是硬阻塞。
未连接 CPRO、未上传目标、未执行任何 HDC/LowCmd/ReleaseMode/SelectMode 或机器人动作。
欲变 READY：先取得交付方确认的 actual_runtime_flags/合同偏差、完成可复现双引擎/原始 trace、
CPRO ARM64 独立构建/CTest/audit/parity/dry-run、审查现场会话脚本，并另获现场当次运动许可。

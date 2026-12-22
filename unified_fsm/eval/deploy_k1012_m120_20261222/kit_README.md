# K1012 m120 合一模型启动工程（DRY_RUN_ONLY · 仅预检存根）

> **`package_status=DRY_RUN_ONLY`；源包 `SIM_ONLY`；`motion_gate=CLOSED`；未获任何运动许可。**
> 本 `kit/` 由交付模板 V3 的 `构建部署包.py --kit-only` 生成后按本模型改写。
> 本包只完成 x86 构建/CTest/audit/C++ oracle tape parity；**没有 CPRO 构建、CPRO CTest/audit、
> CPRO dry-run、launcher 现场运行或真机验收，也没有 `actual_runtime_flags`。**
> 本 kit 是随模板交付的**只预检、默认拒绝**存根，不是 READY 启动工程，也不是 CPRO 一键安装器。

## 身份（只认 SHA256）

| 对象 | 身份 |
|---|---|
| policy_id / deploy.txt 第 1 行 | `k1012_m120` / `k1012_m120` |
| 主模型 | `tree/models/k1012_m120/policy.onnx`（源文件名 `v454r2.onnx`） |
| ONNX SHA256 | `f4e580e7f91d2120b90413b4ac7c8f99e819cfb02bb372f9482e44a72c8571c2` |
| 源交付包 | `AS2W-K1012-m120-Unified-SIM_ONLY-r1.zip` SHA256 `2d15eddf…cdbd5`（见包内 MANIFEST） |
| 冻结源码树指纹 | 以最终 `MANIFEST.json.base_tree.sha256_manifest` 为准 |
| x86 publish 二进制（仅证据，不随包分发） | SHA256 `20eb803d…69c32fef`，3,023,032 B |
| x86 replay 二进制（仅证据，不随包分发） | SHA256 `c6b932e7…01aea8f`，172,112 B |

本包不含 ARM64 预编译二进制。x86 二进制只留 P3 证据，不应拷到 CPRO。

## 按键链（仅为源包装设计参考；本包全部禁止运动）

| 键 | 若未来另行取得 READY/现场许可时的设计语义 | 本包实际行为 |
|---|---|---|
| A | factory stand 200/4 rise tape，固定站姿保持 | **不授权，不能执行** |
| B | 通过固定站门限后同帧直切 PolicyWalk（腿 55/2、轮 0/1 诊断） | **不授权，不能执行** |
| LY / LX / RX | vx / vy / wz；vx 非对称 [-0.8,+1.2]，vy ±0.4，wz ±0.8；控制器内 4/3/6 加速、5/3/6 减速；**不按路由状态自动降速** | **不授权，不能执行** |
| A（PolicyWalk 内） | brake 回 FixedStand | **不授权，不能执行** |
| Y | FixSquat 趴下 | **不授权，不能执行** |
| X / 物理急停 | Passive / 物理急停（运动急停只认这个；Ctrl+C 不是急停） | 仅在真实硬件上有意义；本包不启动运动 |

源包装的 wheel kd1 是 **v449 FSM wrapper 诊断合同**；K1012 m120 原生上楼训练用的是 wheel **kd2**。
两者不一致，`actual_runtime_flags` 未认证。不得把本包的 55/2 + 0/1 说成训练等价，更不得自行改成 kd2
后复用本包证据。换运动合同 = 新 policy revision + 重新 sim2sim/审计/构建。

## 启动工程实际行为

- 两个入口：`启动_USB.cmd`、`启动_WiFi.cmd`（ASCII 内容 + CRLF；辅助网络脚本不是入口）。
- 双击只尝试只读 DryRun（USB/WiFi 入口通过 V3 模板 `run_outdoor_session.ps1`）。
- `启动_*.cmd -go` 在本机即退出 3 并打印 `MOTION BLOCKED`；直接调用 `run_outdoor_session.ps1 -ConfirmMotion`
  也会在任何 HDC/网络/会话调用前退出 3。
- 即使 DryRun，也要求 CPRO 上已另行安装 `tools/run_k1012_m120_field_session.sh` 与对应部署；
  **本包没有构建/安装/验证该 CPRO 会话脚本**，亦没有在本次工作中运行任何 hdc/网络/机器人的命令。
  因此 DryRun 的失败/未运行应记录为阻塞，不应改成 `-go` 或 README 声称可上机。
- `.ps1` 保持 UTF-8 BOM；`.cmd` ASCII + CRLF。不要用编辑器另存为 ANSI/LF。

## 验证摘要（x86 离线，P3）

- `cmake -DAS2W_K1012_M120=ON -DBUILD_TESTING=ON`：`as2w_k1012_m120_controller`、`as2w_k1012_m120_replay`、
  `as2w_k1012_m120_publish` 构建成功。
- CTest **2/2**：`k1012_m120-startup-audit`、`k1012_m120-replay-parity`。
- offline-audit：`HIP FRAME: map hip sign=1`、factory stand 审计、`AS2W_K1012_M120 AUDIT PASS`、`AUDIT PASS`。
- C++ vs 独立 Python oracle（Windows ORT 1.32）378 帧/5 场景：obs 1.788e-7、raw action 4.709e-6、
  memory input 0、memory output 7.451e-9、leg target 3.576e-7、wheel target 2.360e-5（10×放大；
  独立 wrapper/postprocess 公式误差 4.768e-7）。全部门限与原始日志在 `evidence/`。
- 该 parity 证明 C++ 端口、包装缩放、递推记忆与目标链一致，**不证明 MuJoCo/Isaac 性能、硬件时延、
  实机稳定性或整机放行**。正向/负向记忆使用了 oracle seed；自动路由的完整闭环 rollout 仍是源包旧证据，
  未在本次作为新的 sim2sim 验收重跑。

## 已知风险 / 为什么不能 READY

1. 源包 `SIM_ONLY`、`hardware_enabled=false`、`hardware_runtime_certified=false`、无运动许可。
2. wrapper 诊断轮 kd1 vs m120 原生上楼训练轮 kd2 不一致，无认证 `actual_runtime_flags`。
3. 源证据仅支持有限诊断能力：满杆 1.2 完整 FSM 仿真 9/18 登顶、long 0/6；外部降至 0.32 的
   16/18 不得作为默认能力；高速上楼、左右对称、停车恢复未验收。下楼的源验证不等于新实机保证。
4. 本包未改/未加自动减速、未改动作/记忆/包线，不把诊断包装冒充训练等价部署。
5. 没有 CPRO ARM64 构建/CTest/audit/parity/dry-run；kit 只是 fail-closed 模板存根。
6. 引用官方楼梯步态基准 §2–§4（root 高于接触面 ≈0.39 m、pitch ±32°、单轮 4–7 cm、周期 0.43–0.57 s、
   轮持续滚动）仅用于说明诊断域边界；本包没有把该基准当作本策略已通过的验收结论。

## 回滚 / 升级

本包没有在 CPRO 安装任何东西，因此没有可回滚的现役变更；源 r1 交付包和旧策略未被覆盖。
部署方不得将本包写进现役 canonical 或申请运动。未来只有取得新 revision、补齐合同/仿真证据、
重新构建审计并另获 READY 后才能讨论安装和现场流程。不得修改本包状态字段来绕过门禁。

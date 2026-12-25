# 部署说明：`w3L_4000`（ONNX + 参考代码/资产；SIM_ONLY）

> **前提与边界（必读）**：本包是 4000 轮权重的**部署候选交付**，不是最终验收（final 仍 W3.4 `w3a_10000`），**未做真机/DDS/LowCmd/发布/部署验证**。4000 在 **r05** 训练，**轮子目标按 ±12 rad/s 钳制**（F160/机器人合同；见 `weights/training_contract_r05.json`）。若部署平台不执行 ±12 钳制（如 r06 无钳制训练环境），行为会变（见 `eval_ref_noclamp/`），需另行评估/审批。**SIM_ONLY**；真机部署必须另行完成台架/安全评审与签核。

## 1. 接口（ONNX）
- 文件：`weights/policy.onnx`（SHA `fa9a9491d35f3f309edf9784f542fa6dd35d2f9d42031657838e668311453b0c`；ONNX↔torch parity max|diff| = 5.245e-06，见 `weights/export.log`）。
- 输入：`obs`，float32，shape `[batch, 342]`（6 帧历史 × 57 维；**无** critic/地形输入；策略 ONNX 为 actor，encoder 命令盲）。
- 输出：`action`，float32，shape `[batch, 16]`（12 腿 + 4 轮，顺序见下文/代码 `ACTION_ORDER`）。
- 策略频率：**50 Hz**（每拍 20 ms）；物理/执行器：**200 Hz**（4 substeps × 5 ms）。
- `obs` 单帧 57 维（`code/w2_3_env.py::_frame`）：
  `[gyro×0.25 (3), gravity (3), cmd×[2.0,2.0,0.25] (3), dof_err (16), dq×0.05 (16), last_action (16)]`；
  6 帧历史拼接为 342（最新帧在前；顺序按 `w2_3_env.py` / `w3_env.py` 的 `_refresh_hist`/`obs` 实现）。
- 动作后处理（`w3_env.py`）：
  1. `a = clip(action, -100, 100)`；
  2. 腿：`leg[:12] = default[:12] + 0.25 * a[:12]`（位置目标，rad）；
  3. 轮：`wheel_target[12:] = 10.0 * a[12:]`（速度目标，rad/s），**r05/4000 合同再钳制到 ±12 rad/s**；
  4. 执行器：腿 position kp=55/kd=2；轮 velocity kv=2.0/kp=0，力矩 range ±15 N·m；默认站姿/复位高度等见 `code/` 与 `harness_mj` 合同（d4/d5）。

## 2. 参考实现与资产
- `deploy_assets/code/w3_r05_tools/`：训练/环境/导出代码（观测/动作/默认姿态/奖励仅为审计参考；部署只需 obs/action 映射）；`deploy_assets/code/w2_3_env.py`：57 维帧与 6 帧历史实现；`deploy_assets/code/training_contract_r05.json`、`weights/training_contract_r05.json`。
- `deploy_assets/worlds/w3_world.xml`：r05 训练 MuJoCo 世界（SHA `9de0bc4d…`；轮 ±12；可在 MuJoCo 中复现评估环境）。
- `deploy_assets/mjcf/`：W2.6/W1 参考 MJCF（只读拷贝，未改）：
  - `as2w_strict_cylwheel.xml`：W1/W2.6 strict 资产（轮 `<velocity>` ctrlrange **±12**；与 4000 训练钳制一致）；
  - `as2w_strict_sim2sim.xml`：W2.6 sim2sim 资产（轮 `<motor>` ctrlrange **±1000**，**与 4000 训练 ±12 不同**，仅参考；若用于预部署仿真，请显式加 ±12 轮钳制或按目标平台合同核对）。
- `deploy_assets/verify_onnx.py`：加载 ONNX/torch、随机 obs 推理、输出 shape/finite/SHA 检查；运行记录见 `DEPLOY_VERIFY.json`。

## 3. 部署前检查清单（建议逐项打勾）
1. **校验哈希**：`sha256sum -c SHA256SUMS.txt`；确认 `weights/policy.onnx`=`fa9a9491…`、`weights/model_4000.pt`=`d74ef955…`。
2. **接口对齐**：用你方 obs 构造器复现 342 维（6×57；各通道缩放/顺序/最新帧位置必须与 `w2_3_env.py`/`w3_env.py` 一致）；确认 16 维动作顺序、clip ±100、腿 0.25/轮 10 映射。
3. **执行器与限幅**：腿 kp55/kd2、轮 kv2/kp0、轮目标 **±12 rad/s**、力矩 **±15 N·m**、50 Hz 策略/200 Hz 物理。若平台轮限幅不是 ±12，必须先做适配评估（见 `eval_ref_noclamp/`），不要直接部署。
4. **先慢后快**：低速平地直行/转向/停止 → 低速上下台阶 → 坡面/粗糙；记录轮目标/轮速/姿态/接触/摔倒；与 `eval_primary_r05_pm12/` 的通过率对照。
5. **延迟与安全**：真实链路延迟可能 40–80 ms（2–4 拍），训练未覆盖（export.json d12：注入 40 ms 时零指令倾斜 p95 由 2.59°→31.62°）；必须加缓冲/限幅/急停/跌倒检测/机械保护；先做悬空/低增益/限速台架。
6. **回退**：若台架/真机异常，回退 `fallback_w3a_200/`（W3.1 last-good；±12 同合同；flat175/A108 88/B92/slope152/1/39；gait12；60/60；见 `fallback_w3a_200/README.md`）。
7. **签核**：真机部署前需项目/安全负责人评审；本包不含 DDS/LowCmd/publisher/部署脚本，也不含任何真机验证结论。

## 4. 已知差距（必须与性能一起阅读）
- **训练/评估合同**：4000 为 r05 长跑 ±12 轮钳制、F160-like 训练；`export.json` 的 `contract_deviations` d1–d15 记录了与上游参考的差异（非轮碰撞表示 d1/d13、轮长 d2、增益 d3、站姿/高度 d4/d5、编码器命令盲 d6、接触参数 d7、地形 d9、DR d10、sim2sim MJCF d11、延迟覆盖 d12、d14/d15 奖励开关未启用等）。
- **旧门 formal 未过**：strict 7/9（knee_x、zero 失败）、gait 11/12、long 23/24；continue strict 7<8；旧门 formal 不是通过状态。
- **场景短板**：flat `fwd0.80` 0/6（去钳制参考下 C2/w3a/4000 也 0/6）；`down_08/12/16` 24/24 摔；`up_20/t45/long` 仍高；`rough_stones` current-critic 价值 .358（与 probe rough 0/48 背离；critic 风险）；A108 side 3、outside 16（20 级低速接近偏慢，非侧向越界）；B 99（fall2/side7）；四腿 0/10。
- **no-clamp 新环境参考**（`eval_ref_noclamp/`）：4000 在去钳制环境重测 A105/flat179/B99/slope165/2/44/probe 179/480 .2392、oldgate strict7/gait11/long23/zero12/cone165/stairs12、outside16；与 r05 ±12 口径不可直接混用。
- **历史口径**：r05 的 2000/3500 交付包与 w3a_200 参考均为 ±12 口径；3250 因真实 60 组缺失 HOLD（不作候选）；r06 无钳制训练为研究延续（4500 测试不优于 4000；继续至 6000），4000 为本次部署包选择。

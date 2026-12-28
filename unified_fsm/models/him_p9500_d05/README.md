# HIM-P9500-D05 r01 joint01 student_048 — D05 下坡转向课程（round48 中间点；HOLD / SIM_ONLY）

> **HOLD / SIM_ONLY / 研究非候选 / 不可真机**。D05 r01 已在 P3 完成 64 轮长训（`r01/joint01/END.json`: rounds 64, complete_training true, updates 89600, sim_only true, promotable false, END 19:08）；**用户指定加入的是 `student_048.onnx`（round 48 中间点）**，最终点为 `student_064`（也在 P3，未加入；指标见下）。默认仍 `w3l_2000`。
> FSM 键名 **`him_p9500_d05`**；**键盘 `x`** / `--model him_p9500_d05` / **手柄 D-pad ↑ 第8档**（2000→3500→4000→7000→A500→HIM-D01→HIM-D04-032→**HIM-D05-048**→PP5→2000）；HUD：`HIM-P9500-D05 student_048  [SIM_ONLY/HOLD]`；左下 `x=D05-048`。

## 文件与 SHA（P3 `/home/robot/as2w-him-p9500-d05-20261228/r01/joint01/`）

- `policy.onnx`（= `student_048.onnx`）SHA **`66fcab5664429aeb29d26491719085cb98f61d79eb709939cf3034b74f83fe75`**（1,253,305 B；parity 2.38e-06 / 800 frames）
- `student_048.pt` SHA **`8f971b6ed061d92c3f84d8a7f4556135a5074b0b8c09c03343a02169cf736d6b`**（本地未存 PT；SHA 来自 P3）
- `student_048.runtime.json` SHA **`b4a9dc36b6c6f653914be2affb187bafe3fd5f76037a7df71737602fc6c742d7`**
- `policy_id = HIM-P9500-D05-joint01-student_048`；`model_sha 8f971b6e…`；`onnx_sha256 66fcab56…`；`training_contract 41b36f82d755da03fa229670d81a21a85b22764ddbeec15f97a3a14e81835539`；`parent_pt efef337a…` / `parent_onnx 019d7961…`（D03 long01 ppo_0100）；`teacher_pt 14c0dc22…`（P9500，不加载）；`teacher_at_inference false`、`phase_at_inference false`；`critic = stale; recalibrate before PPO`；`mode dagger`；`hold true`、`promotable false`、`sim_only true`、`continue_training false`。
- 合同：**`actual_runtime_flags` 与 D04 student_032 逐项相等**（已校验 `True`）：HIM342 342→16、内嵌命令盲估计器+actor+Head24、q−q0 轮槽0、实测 dq×.05、cmd×[2,2,.25]、leg .25/wheel 10/alpha1.0、无 cap/soft、实测轮 dq、**NO-CLAMP ±1000**、legs 55/2、wheels 0/2、50/200 Hz、无 heading/gait、wheel mesh；不加载 teacher。

## D05 是什么

- D05 = **在 D04 配方上加“下坡转向”训练课程**：D04 samples4.py 在所有地形只设 vx；D05 仅在下坡指令加 wz 分量：每轮 79 个下坡环境，−10/-15/-20° 各选 12 个（共 36）带转向，正负起转各 6，保留 43 直下；峰值 0.35–1.0 rad/s，含停顿与连续反打；vx/vy/非下坡 wz/起点/场景顺序/学生占比/推扰分配不变。父点 D03 `ppo_0100`；D04 student_032 是另一条后处理试验基线，未混回训练；r01 其余保持 D04：Isaac Lab GPU PhysX、1024 env、1800 步/轮、1400 updates/轮、64 轮、五组配比。
- 源文档：`eval/him_p9500_d05/README.md`（预检）、`P3_START_SNAPSHOT.md`、`P3_audits_STATUS_20261228.md`、`P3_round_048.json`、`P3_student_048.json`、`P3_END.json`；本地源 `02-训练/源码/HIM-D05-下坡转向课程-20261228/`（README/precheck/schedule.patch/prepare.py 亦复制）。

## P3 核验（D05 r01 `audits/STATUS.md`；Isaac Lab 仿真；每平地命令 8 个配对样本）

| 模型 | 零速 cm | 前0.8 | 倒0.8 | 高姿态/160 | 早停/160 | 跟踪/160 | 平地综合/160 | 短上/96 | 长上/48 | 短下/96 | 长下/48 | 上坡/72 | 下坡/72 | 推扰/48 | 初倾/24 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| D03-100（父） | 35.59 | 35.15 | 34.25 | 0 | 0 | 82 | 0 | 96 | 43 | 96 | 48 | 72 | 72 | 44 | 24 |
| **student_048（已加入）** | 45.00 | 44.77 | 44.76 | **160** | **0** | 88 | 88 | 95 | 40 | 96 | 48 | 72 | **71** | **40** | 24 |
| student_064（最终，未加入） | 45.01 | 44.82 | — | 158 | 2 | 88 | 80 | 96 | 40 | 96 | 48 | 72 | 68 | 37 | 24 |
| avg_064 | 45.01 | 44.81 | — | 157 | 2 | 88 | 80 | 95 | 40 | 96 | 48 | 72 | 67 | 38 | 24 |

- 048 round48 summary：flat early 4/160（另矩阵）、push 40/48、tilt 24/24、up 95/96、long_up 40/48、down 96/96、long_down 48/48；`up.entry_high 96`；`round_048.json` 中 early 0 等见 P3。
- 相比 D04（同 P3 矩阵）：下坡 **66→71/72**、推扰 **32→40/48**、高姿态 160/160、早停 0、长上 40/48 不变；**平地跟踪仍 88/160、长上 40/48、短上 95/96**；最终 064 在高姿态(158)/早停(2)/平地综合(80)/推扰(37)/下坡(68) 退化，故用户选 048 合理但**仍是 HOLD**。
- 仍无完整旧门/独立第二引擎/真机验收；critic stale；未替换 032/D04/交付包。

## FSM 接入与烟测（P3；F160-native world；sim2sim，不等同 Isaac/真机）

- `self.d05 = W2Pilot(self.sim, him_p9500_d05 policy)`；加入 `HIM_MODELS`（同 HIM 指令映射：满 W→vx .80、vy±.40、wz±1.0、`z` slow→.40）；`_set_wheel_limit` NO-CLAMP ±1000；`reset_lane`/`_enter_walk`/切换/自动 V12 重接列表含 D05；`--policy-him-d05` 可覆盖路径（SHA 校验）。
- **flat 满 W 3 s**：cmd (.8,0,0)，dx +2.55、vx_med **.94**、vx_end .94、up_min .999、**z_med .362**——FSM 中 D05 平地姿态明显低于 D04（z_med .453）；与 Isaac STATUS `45.00 cm` 高姿态不一致，属 sim2sim 差异，必须留观；不要拿 D05 当高姿态平地候选。
- flat 2.5 s：dx 2.08、vx_end .94、up .999、z_med .362；CLI flat→FS x 7.63 z .45；**lab `--slow` 8 s→FS z .92 up_min .96**；**wide 满 W 4 s→FS z .94 up_min .95 稳**（同 world D04 在 wide 摔；D05 稳）。
- 测试 `test_him_d05_student048` 2 条报告通过；综合 **102 OK / 2 FAIL**（2 仍为原有 F160 lab+10°/flightB 楼梯；W3 key/clamp/CLI、D-pad 9 循环、HUD 全含 D05）。
- P3 当前 GUI **PID 571507（18:26:11 启动）**：包含 PP5（18:14 上传）与统一手柄层，但 **不含 D05（19:15:57 上传）**；19:17 CSV 活跃（用户测试中，未打断）→ 关窗重启 `./run.sh --lane lab` 后按 `x` / D-pad↑ 第8档测试 D05。

## 边界

- **HOLD / SIM_ONLY / 研究非候选 / 不可真机**；048 是 round48 中间点，r01 最终 student_064 未加入（未优于 048）；不替换 D04/PP5/032/交付包；不改训练/部署/冻结权重。
- D05 目标主要是下坡转向/推扰改善；平地跟踪/长上梯/短上梯仍不完美；FSM flat 姿态低（z≈.36）与 Isaac 高姿态 160/160 有 sim2sim 差异；仅烟测+测试，不等同 64 轮训练矩阵或真机。

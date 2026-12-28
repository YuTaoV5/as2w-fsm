# HIM-P9500-D04 student_032 — 原始第 32 轮权重（非 avg_032；HOLD / SIM_ONLY）

> **用户当前唯一首选真机候选 = D04 student_032 原始权重**；但 **HOLD / SIM_ONLY / 暂不建议真机**。本目录只做新 FSM 接入与测试，不改权重/训练/部署合同，不做真机放行。
> FSM 键名 **`him_p9500_d04`**；**键盘 `y`** / `--model him_p9500_d04` / **手柄 D-pad ↑ 第7档**（2000→3500→4000→7000→A500→HIM-D01→**HIM-D04-032**→2000）；默认仍 `w3l_2000`。
> HUD：`HIM-P9500-D04 student_032  [SIM_ONLY/HOLD]`；左下 `y=D04-032`。

## 文件与 SHA（P3 `/home/robot/as2w-him-p9500-d04-20261228/joint01/`；本地镜像 `02-训练/权重与checkpoint/HIM-P9500-D04-SIM_ONLY-20261228/`）

- `policy.onnx`（= `student_032.onnx`）SHA **`0a7eb83504e6b73931fd5341a6c07c129be17c956f0062a702c1a055827c0c82`**（1,253,305 B；parity 2.86e-06 / 800 frames；输入 `obs`[1,342] → `actions`[1,16]）
- `student_032.pt` SHA **`928276c63e7b2dec11d88e1f248225ab6b38704b0539ff1e7a13814cee77cda0`**
- `student_032.runtime.json` SHA **`44e2f1815ab5088627abd4ea918fdec7b4a32a28b7c51c1a4fc3a74113a5fca9`**（`policy_id = HIM-P9500-D04-joint01-student_032`；`training_contract 288980a7…`；`model_sha 928276c6…`；`onnx_sha256 0a7eb835…`；`parent_pt efef337a…` D03 long01；`teacher_pt 14c0dc22…` P9500 不加载；`teacher_at_inference false`、`phase_at_inference false`；`critic = stale; recalibrate before PPO`；`hold true`、`promotable false`、`sim_only true`）
- 源 README/训练与核验脚本、P3 证据：`../../eval/him_p9500_d04/`（`README.md`、`P3_audits_STATUS_20261228.md`、`P3_round_032.json`、`P3_student_032.json`、`TRAIN.sha256`/`CORE.sha256` 等）。

## 用户复核（2026-12-28；用户选定 student_032 原始权重，非 avg_032）

| 指标 | student_032 | avg_032 |
|---|---:|---:|
| 平地高度 | 160/160 | 160/160 |
| 髋关节姿态 | **160/160** | 159/160 |
| 平地速度跟踪 | 88/160 | **96/160** |
| 固定平地回放早停 | **2 次** | 4 次 |
| 短楼梯 | 96/96 | 96/96 |
| 长楼梯 | **40/48** | 39/48 |
| 实景楼梯 | 48/48 | 48/48 |
| 新起点楼梯 | 63/64 | 63/64 |
| 楼梯 PD 估算峰值 | **46.23 Nm** | 50.50 Nm |
| 下坡 | 66/72 | **69/72** |
| 推扰恢复 | 32/48 | 32/48 |

用户判断：**暂不建议真机**。待解决：
1. 高速平地固定回放仍有 **两次提前终止**；
2. **推扰恢复仅 32/48**，**过渡姿态门未通过**；
3. 必须完成 **HIM342 控制合同与部署程序的逐拍对齐**，**尤其不能直接沿用 P9500 的控制配置**。
楼梯姿态继续引用《官方楼梯步态基准》§2–§4：相对接触面根高约 0.39 m、单轮抬升 4–7 cm、周期 0.43–0.57 s、轮速 6–11 rad/s。

P3 `audits/STATUS.md`（16:48 抓取，训练已到 round 56；用户称最新完整验收点仍是 32，第 40 轮时仍在进行）里 student_032 的新矩阵：高姿态 160/160、早停 0/160、跟踪 88、平地综合 88、五级上 96、二十级上 40、五级下 96、二十级下 48、上坡 72、下坡 66、推扰 32、初倾 24；全部 HOLD。两套矩阵口径不同（用户表含固定平地回放/实景/新起点/PD 估算），分别报告，不混用。

## 运行合同（与 D01 dag2 逐项核对：仅权重不同；同一 HIM342 合同）

- **HIM342 单 342→16 网络**（内嵌命令盲估计器 + actor + Head24；不加载 P9500/D03/fsall16/teacher phase/gait clock/heading）；`architecture: HIM342 actor and Head24, frozen estimator`。
- 观测 342 = 6×57 最新帧在前：`gyro_body×.25, gravity_body, cmd×[2,2,.25], q−q0(轮槽0), 实测 dq×.05(含轮), 上一拍实际动作`；首帧×6、last_action 0。
- q0 `[-.15,.60,-1.20,+.15,.60,-1.20]*2+[0]*4`；腿 `q0+0.25*a[:12]`，轮 `10*a[12:]`；clip ±100；alpha 1.0；无 cap/soft；`wheel_feedback=true`（signed measured wheel dq）；legs kp55/kd2、wheels kp0/kd2、轮力矩 ±15 N·m；50 Hz/200 Hz；髋读写 +1；**NO-CLAMP 轮目标 `ctrllimited=False, ctrlrange ±1000`**（同 D01/7000/A500；2000/3500/4000/legacy ±12）。
- FSM 指令包线：满 W→vx **+0.80**、S→−0.80、A/D→vy ±0.40、Q/E→wz ±1.00；`z` slow ×0.5→vx **0.40**；`--him-fwd-max` 同时作用于 D01/D04。
- 切换/重接/`reset_lane` 调 `self.d04.reset()`（清 history/last_action）；`_set_wheel_limit` 按模型设置/恢复；自动 V12 起身后重接列表已含 D04。

## FSM 烟测（P3；MuJoCo F160 legacy world；sim2sim，不等同于 Isaac/真机）

- **flat 满 W 3 s**：cmd (.8,0,0)，dx +2.53 m，vx_med .88（FSM 比 Isaac 的 .716 快；sim2sim 差异），up_min 1.0，**z_med .453 / z_end .45（高姿态；对比 D01 dag2 z≈.35）**；FS z .452 up 1.0 稳定。
- `z` slow：cmd .40；strafe cmd (0,.4,0)；turn cmd (0,0,1.0)。
- **lab `--slow` 8 s**：F160WALK x 3.07、z .834（up .9976）→ FS z .894、up .979 稳定。
- **wide 满 W 4 s**：F160WALK z .807/up .996 → FS→PASSIVE（摔，同 D01）——先测 flat / lab `--slow`，wide 满 W 暂不稳。
- 测试 `test_him_d04_student032` 通过；综合 **97 OK / 2 FAIL**（2 FAIL 仍为原有 F160 lab+10°/flightB 楼梯；D04 新增 2 条报告）。
- 用户 16:50:39 重启的 P3 GUI PID 519139 已加载 D04（代码 mtime 16:50:13 < 进程启动）；`logs/gui_20261228_165041.csv` 已出现 `him_p9500_d04` 行（含 lab F160WALK，z≈.450，高姿态）；未重启其窗口。

## 边界（必读）

- **HOLD / SIM_ONLY / 非候选 / 未真机放行**；用户明确“暂不建议真机”。不要拿 FSM 烟测或 Isaac 分项当部署验收。
- 仍缺：部署侧 HIM342 逐拍合同对齐、P9500 控制配置不可照搬、高速平地 2 次早停、推扰 32/48、过渡姿态门、critic 未重新拟合；训练仍在继续（用户：39 轮完成/40 轮进行；P3 16:48 已到 56 轮）；不得用未验收的 40/48/56 权重替换 32。
- 深蹲/下楼冲击/上坡/高速弧线/复合指令仍按 D04 README 与用户复核（高姿态仅在特定门/矩阵 160/160，不等于全程高姿态或完整越障）。
- 新 FSM 正常模式里的 D04 仍跑 F160-native plant；未改 P3 部署/训练/冻结权重；不碰真机/DDS/LowCmd。

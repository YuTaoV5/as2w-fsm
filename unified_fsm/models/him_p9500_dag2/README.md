# HIM-P9500-D01-dag2 — P1_500 HIMLoco + P9500 教师快速蒸馏（研究权重，SIM_ONLY）

> **研究权重 / 非候选 / SIM_ONLY / 未真机放行**。教师 P9500 仅训练/蒸馏用，推理不加载；无航向保持、无步态时钟、无额外轮速钳制。
> FSM 键名 **`him_p9500_dag2`**；**键盘 `h`** / `--model him_p9500_dag2` / **手柄 D-pad ↑ 第6档**（2000→3500→4000→7000→A500→HIM-P9500→2000）；默认仍 `w3l_2000`。
> HUD：`HIM-P9500-D01-dag2  [SIM_ONLY]`。

## 文件与 SHA

- `policy.onnx`（= `dag2.onnx`）SHA **`a3d905fe53510bc7b20bff75b20860e3a9031bba5b77106ba2ac10395b1792e0`**（1,253,305 B；parity max|diff| 3.81e-06 / 2261 frames；输入 `obs`[1,342]，输出 `actions`[1,16]）
- `dag2.pt` SHA **`5767051db9c313a646111d50f1bb6ff56ccddd103fd6d76e1ce974fb8cc22fe8`**（P1_500 父点 `5731a52b…`；教师 `14c0dc22…` 不加载）
- `dag2.runtime.json` / `dag2.manifest.json`（运行合同/清单，源 `02-训练/权重与checkpoint/HIM-P9500-D01-SIM_ONLY-20261228/`）；完整报告/复跑脚本在 `../../eval/him_p9500_dag2/` 与 `02-训练/源码/HIM-P9500-D01-20261228/README.md`。

## 运行合同（与 FSM `W2Pilot` 对齐，轮限幅按模型隔离）

- **HIM342 原网络**：单 342→16 网络（内嵌命令盲 HIM 估计器 + actor + Head24）；**不加载 P9500/教师相位/步态时钟/航向**。
- 观测 342 = 6×57，最新帧在前；每帧 `[gyro_body×0.25(3), gravity_body(3), cmd×[2,2,0.25](3), q−q0(16，轮槽0), 实测 dq×0.05(16，含轮), 上一拍实际动作(16)]`；复位首帧重复 6 次、last_action 0。
- q0 = `[-0.15,0.60,-1.20, +0.15,0.60,-1.20]*2 + [0,0,0,0]`；腿目标 `q0+0.25*a[:12]`；轮目标 `10*a[12:]`；动作 clip ±100；`leg_action_alpha=1.0`；`wheel_action_cap=None`；无 leg soft limit；`heading_assist=false`；`wheel_gain_baked=false`。
- 执行器：腿 kp55/kd2、轮 kp0/kd2、轮力矩 ±15 N·m；50 Hz 策略 / 200 Hz 物理；髋读写 +1、目标 +1；**轮目标 ctrlrange=±1000 / no-clamp**（HIM 合同 `wheel_ctrlrange=1000`）→ FSM `_set_wheel_limit` 对 HIM 设 `ctrllimited=False ±1000`；2000/3500/4000/legacy 仍 ±12。
- **FSM 指令包线**：满 W→vx **+0.80**、满 S→−0.80、A/D→vy ±0.40、Q/E→wz ±1.00；`z` slow ×0.5 → vx **0.40**（对应其 0.40 补测）；`--him-fwd-max` 可改。
- 切换/重接时 `p9500.reset()` 清空 history/last_action；`reset_lane` 亦重置。轮限幅切换由 `_set_wheel_limit` 恢复。

## 蒸馏效果（来自用户/源 README；Isaac Lab GPU PhysX 同一评估）

| 测试 | 原 HIMLoco | P9500 教师 | DAgger 1 | **DAgger 2** |
|---|---:|---:|---:|---:|
| 平地提前终止 /162 ↓ | 22 | 1 | 2 | **3** |
| 上楼梯 /32 | 6 | 32 | 29 | **32** |
| 下楼梯 /32 | 0 | 32 | 32 | **32** |
| 上坡 /24 | 9 | 8 | 7 | **7** |
| 下坡 /24 | 5 | 24 | 18 | **24** |

独立 ONNX：长程平地早停 5/64→**0/64**；0.40 楼 8/64→**61/64**；0.75 楼 8/64→**64/64**；0.40 坡 38/48→**40/48**；0.75 坡 17/48→**44/48**。
已知问题：0.80 vx 实测≈0.60；0.60 时 15°/20° 上坡未按时；wz±0.90 实测≈±0.62（原≈0.79）；上楼根高≈0.352 m/下楼≈0.311 m（深蹲）；下楼小腿净接触峰≈2317 N 待定位；critic 仍是旧 P1_500（未拟合新 actor）；无完整旧门/独立第二引擎/真机验收。

## FSM 烟测（P3，SIM_ONLY；不等同于 Isaac 评估）

- flat 满 W 3 s：cmd (0.80,0,0)，dx +2.15 m，vx_med .78（FSM 中比 Isaac 的≈.60 快；sim2sim 差异），vx_end .78，up_min .997，z_end .35（HIM 低姿态）；F160WALK → FS（x 7.16，z .453，up 1.0）。
- `z` slow：cmd .40；strafe cmd (0,.4,0)；turn cmd (0,0,1.0)。
- lab `--slow` 8 s：F160WALK z .914（up .996）→ FS z .973 up .979（x 3.07）；可上 lab。
- **wide 满 W 4 s：F160WALK 到 z .791/up .964 后 FS→PASSIVE（摔）**；请先在 flat / lab `--slow` 测试，wide 满 W 暂不稳。
- 轮限幅：HIM 进入 `ctrllimited=False ±1000`；切 `j`→2000 恢复 `True ±12`；切 `h` 回 HIM；测试逐项验证。
- 综合测试 **93 OK / 2 FAIL**（2 FAIL 仍为原有 F160 lab+10°/flightB 楼梯）；HIM 键 h/包线/slow/NO-CLAMP/pilot reset/CLI flat+lab smoke 通过。

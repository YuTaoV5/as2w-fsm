# 真正单窗口/单进程：新 FSM 内建 AnyMotion 模式（2026-12-28）

- 详述/操作：`../../../docs/single-window-anymotion-20261228.md`。
- 默认 `./run.sh` 新 FSM：`F`/`R2+R3` → 关闭自己的 viewer → **同一进程** `anymotion_single.run_anymotion_mode()`（旧 `as2w_fsm` 的 `Sim/FSM/LiveMotion/MotionPicker` 作为库；老 AS2-W 1.25ms plant；新 HUD + AnyMotion 选择提示 + picker；`Y+1..104+Enter`、手柄 R2 层；相机 `C/X/L3` follow→chase→free）→ `F/Esc/关窗` → 同进程重开新 FSM viewer，**权重/位姿/状态保留**；不再启动老 FSM 进程/窗口。
- 新 FSM 相机 `C`/`L3` chase↔free；权重九档不变。
- 证据：
  - `test_unified_fsm_103_ok_2_fail.log`（**103 OK / 2 FAIL**；2 已知 F160 lab+10°/flightB 楼梯；single-window test OK: run.sh=True py=True single=True gamepad=True hud=True | old=/home/robot/as2w_fsm oldcam=True）；
  - `single_window_F_Y100_x_F.log`：Xvfb+pty `F` → 同进程 AnyMotion 模式（`[AnyMotion] type 1..104 then Enter`、`Y100`→`armed ['Q2Q_jump']`、`x`→`camera -> chase`、`F`→`return to new FSM` → mode exited → 新 FSM 重开）；
  - `single_window_D05_F_Q2Q_camera_F_return.log`：先 `x` 切 D05 → `F` → AnyMotion → `y100` → **`Q2Q_jump -> FACTORY_STAND pass=True`**（129 steps、max_xy .35、full/task_success true）→ `x` chase → `x` free → `F` 返回；返回后新 CSV `gui_20261228_202748.csv` 仍 him_p9500_d05（670 行）→ 权重/状态保留。
- P3：新代码 20:25:57 上传；**当前 GUI PID 623222（20:21:44 启动）早于上传→仍是上一版，需关窗重启 `./run.sh`**；误删的当前会话 CSV 已从 `/proc/623222/fd/13` 恢复部分到 `logs/gui_20261228_202146.recovered.csv`（611 行，至 20:33）。
- 边界：SIM_ONLY；AnyMotion 阶段仍用老 AS2-W plant（新 FSM 暂停）；不能在该模式切新 F160-native 权重（回新 FSM 后原权重保留）；真实显示器人工鼠标/Xvfb 完整交互与 104 动作逐个重放未做（Q2Q_jump 已过、老 104 清单/headless 已验）；不构成真机许可。

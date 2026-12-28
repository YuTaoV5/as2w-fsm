# 一个 FSM 会话：权重 + AnyMotion 暂停/恢复 + 视角切换/跟随（2026-12-28，SIM_ONLY）

- 方案/操作表：`../../../docs/unified-camera-anymotion-20261228.md`。
- 新 FSM 默认 `./run.sh`：
  - 权重九档（D-pad↑ / `j k l i p h y x t`）不变；
  - 相机 `C` / 手柄 `L3`：`chase ↔ free`；`PS=stop`；
  - `F` / `R2+R3`：**暂停**新 FSM（`gp.pause()`、stdin 不读、sim 不走；权重/位姿/lane/相机保留）→ 老 AS2-W AnyMotion 子窗口（`--unified-pad`）→ 关闭子窗口 → `gp.resume()` 原地恢复（无 reset）。
- 老 AnyMotion 窗口相机：`x` / 手柄 `L3`（单按；`R2+L3` 仍预览）循环 **follow（默认 az315 第三人称位置跟随）→ chase（跟随机器人 yaw，−27°/−3.2）→ free（鼠标；lookat 跟随）**；终端 `[view] camera -> …`；`[keys]`/`[pad]` 已加 `x`/`L3=视角`。
- 测试：`test_unified_fsm_103_ok_2_fail.log`（**103 OK / 2 FAIL**；2 为已知 F160 lab+10°/flightB 楼梯；`test_anymotion_inline_entry` 更新为 pause/child/resume + old camera static `cam=True`；gamepad R2+R3；HUD ANYMOTION）。
- 证据：
  - `old_fsm_camera_x_toggle.log`：老 FSM `x` ×3 → `[view] camera -> chase/free/follow`；
  - `new_F_anymotion_camera_x.log`：新 FSM 默认 `F` → `[anymotion] 暂停新 FSM…` → 老 AnyMotion `[AnyMotion] Y + 1..104 + Enter`、`[view] 默认相机 follow` → 老窗口 `x` ×3 → chase/free/follow；
  - `new_resume_after_anymotion_close.log`：终止老 FSM 子进程（模拟关窗）→ `[anymotion] AnyMotion 窗口关闭 → 恢复新 FSM（权重/位姿/相机保留）`，同进程继续。
- P3：当前 GUI PID **609504（19:57:31 启动）** 晚于新 FSM（19:54:22）/老 FSM（19:55:45）上传 → 已加载全部新功能；19:59 活跃。
- 边界：SIM_ONLY；AnyMotion 需老 1.25ms 力矩 plant，故为**前台老 AS2-W 子窗口**（新 FSM 冻结在后面；两个窗口短暂并存；关闭子窗口回原状态）；不能在 AnyMotion 子窗口切新 F160-native 权重；未在真实显示器人工点 X（用终止子进程验证退出/恢复路径）；不构成真机许可。

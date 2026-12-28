# 真正单窗口/单进程：新 FSM 内建 AnyMotion 模式（2026-12-28 最终版）

用户反馈：“运行 `run.sh` 还是 anymotion 和 fsm 是分开的”。此前版本是**新 FSM 暂停 + 另开老 `as2w_fsm.py` 子窗口**，确实是两个 FSM 窗口。本版改为**同一个新 FSM 进程、同一时间只有一个窗口**：

```
默认 ./run.sh → 新 FSM 窗口（F160-native；权重九档 + 相机 C/L3 chase↔free）
    │  按 F / 手柄 R2+R3
    ▼
新 FSM 关闭自己的 viewer → 同一进程内运行 AnyMotion 模式
    （老 AS2-W 1.25ms 力矩 plant 作为库：old Sim/FSM/LiveMotion/MotionPicker；
     新 FSM 风格 HUD 文字 + AnyMotion 原版选择提示 + picker 标签；
     相机 C/X/L3：follow → chase → free；Y+1..104+Enter / 手柄 R2 层）
    │  F / Esc / 关闭 AnyMotion 窗口
    ▼
同一进程重开新 FSM viewer：原权重（如 D05）、位姿、lane、状态保留
```

- **不再启动老 `as2w_fsm.py` 程序，不再有第二个 FSM 窗口**（`run.sh` 的旧 child/exit42 路径保留为兜底但正常不触发）。
- AnyMotion 物理仍是**老 AS2-W 1.25ms Euler+pyramidal 力矩 plant**（v0.1.0 release_v010 的硬约束）；因此新 FSM 在 AnyMotion 模式期间暂停 F160-native 步进，返回后从暂停点继续。**不是把 AnyMotion 硬搬到 F160-native plant**（那会改变物理、无验收依据）。
- 一次只有一个 viewer 窗口；新 FSM 的权重/位姿/相机状态保存在 `fsm` 对象里，重开 viewer 后继续。

## 操作

| 场景 | 操作 |
|---|---|
| 新 FSM | 权重 `D-pad↑` / `j k l i p h y x t`（默认 w3l_2000；D04 `y`；D05 `x`；PP5 `t`）；相机 `C` / 手柄 `L3`：`chase ↔ free`；`PS=stop` |
| 新 FSM → AnyMotion | **`F`** 或 **`R2+R3`**：新 FSM viewer 关闭 → 同进程 AnyMotion 模式（旧 FSM 窗口不再出现） |
| AnyMotion 选择 | 键盘 `Y` + 编号 + `Enter`；手柄按住 `R2`：`←/→` 选动作、`↑/↓` 家族、`L2`（先 R2 再新扣）或 `R3` 播放、`L3` 预览、`□100 △82 ○70 L1 103 R1 94` 直选；`C/X/手柄L3` 相机 `follow → chase → free`；`F` / `Esc` 返回新 FSM（也可直接关闭 AnyMotion 窗口） |
| AnyMotion 结束 | 重开新 FSM viewer，**权重/位姿/状态保留**（实测：先切 D05 `x`，AnyMotion 返回后新 CSV 仍 `him_p9500_d05`；先 `Q2Q_jump pass=True`） |
| 仍可直达 | `./run.sh --anymotion-menu` / `--legacy-as2w` / `--anymotion 100,94,82` / `--list-anymotion` 走老 FSM 独立路径（保留旧证据） |

- AnyMotion 模式 HUD（顶部中央）：`ANYMOTION in the SAME new-FSM process — F / Esc (or close window) returns to new FSM with weight/pose kept`；左上 `MODE ANYMOTION [AS2-W 1.25ms plant]`；右上 `STATE <fsm> <clip> cam <mode>`；底部选择/相机提示与 `z/up/t/arm/digits`。
- AnyMotion 模式下 `F`/`Esc` 返回新 FSM（不触发老 sideflip）；`x`/`c`/手柄 `L3` 相机；`Y`+数字+Enter 选动作。手柄 `R2+L3` 仍是 AnyMotion 预览。
- 返回后新 FSM 相机复位为默认 chase（新 FSM 权重/位姿/状态保留）；新开一个 GUI CSV 日志文件（前一段日志在切换前已关闭保存）。

## 实现

- 新 `unified_fsm/anymotion_single.py`：`run_anymotion_mode(old_dir, no_gamepad, gamepad_dev, debug)`：
  - 动态从 old dir import `as2w_fsm`，`old.build(ns)` 构建老 AS2-W `Sim`+skills（实测 IsaacLab Python/MuJoCo 3.12 下 0.3s；`torque=True`、nq23/nv22/nu16）；`old.FSM(sim, skills, "FACTORY_STAND")`；`MotionPicker`；`old.Gamepad(unified_pad=True)`；`mujoco.viewer.launch_passive(sim.model, sim.data, key_callback=key_cb)`。
  - 驱动老 FSM：`fsm.request("AM/"+token)` → `out=fsm.step(np.zeros(3))` → `sim.self_stepped` 分支否则 `sim.apply(out); sim.step()` → `sim.update_colors()`；每拍相机/HUD/picker；`win.set_texts` 5 个文字框。
  - 键盘：`Y`+1..104+Enter；`F`/`Esc` 退出；`x`/`c` 相机；窗口 key_cb 与 stdin cbreak 线程都接。手柄：旧 `Gamepad`+`MotionPicker.resolve`（R2 层 AM/ 选择；`camera` L3；其他忽略/提示）。
  - 相机 `follow`（默认旧 az315/elev−18/dist3.2 位置跟随）→ `chase`（az=机器人 yaw 平滑，−27°/3.2）→ `free`（鼠标，lookat 跟随）。
- `unified_fsm.py`：GUI viewer 主体包在 `while True:`；`F`/`R2+R3` 设 `anymotion_switch` → 当前 viewer 关闭（finally 停 stdin/gp/ticklog）→ `run_anymotion_mode(...)` → 同进程 `continue` 重开新 FSM viewer（`fsm` 保留权重/位姿/状态）；正常关窗则 `break`。HUD 第5行改为 `ANYMOTION F / R2+R3 → 同窗口 AnyMotion 模式 [AS2-W plant] ... F/Esc 返回`；横幅/按键提示更新。**不再** `gp.pause()+subprocess.run`（上一版）。
- `gamepad.py`：R2+R3→`anymotion` 不变（另保留 `pause/resume` 方法未用）；`as2w_fsm.py`：上一提交的老窗口相机 `x`/`L3`（仅老 FSM 独立路径用）保留；`run.sh`：wrapper fallback 保留。
- 测试：`test_anymotion_inline_entry` 改为 single-window static（`from anymotion_single import run_anymotion_mode`、`while True`、无 `subprocess.run`/`gp.pause`、`anymotion_single` 的 old.build/old.FSM/AM/launch_passive/set_texts/toggle_cam/picker.draw、HUD `F / R2+R3`+`同窗口 AnyMotion 模式`、老相机 static）；`test_gamepad` R2+R3；`test_hud_overlay` 5 行；其余不变。

## 复验（P3；SIM_ONLY）

- 综合测试 **103 OK / 2 FAIL**（2 FAIL 仍为原有 F160 `lab +10°`/`flightB` 楼梯；`AnyMotion single-window entry` OK：`run.sh=True py=True single=True gamepad=True hud=True | old=/home/robot/as2w_fsm oldcam=True`）。`eval/single_window_anymotion_20261228/test_unified_fsm_103_ok_2_fail.log`。
- **Xvfb + pty 单窗口实测**（`single_window_F_Y100_x_F.log`）：`./run.sh --no-gamepad` → `F` → `[anymotion] 同进程切换 AnyMotion 模式...`、`[anymotion] 同进程 AnyMotion 模式...` → `[AnyMotion] type 1..104 then Enter...` →（`y100`）`[AnyMotion] armed ['Q2Q_jump']` → `x` → `[view] camera -> chase` → `F` → `[AnyMotion] return to new FSM` → `[AnyMotion] mode exited -> returning to new FSM (weight/pose state kept)` → `[anymotion] AnyMotion 结束 → 返回新 FSM（权重/位姿/相机保留）` → **新 FSM 重新启动日志（无窗口切换/无老 FSM 进程）**。
- **权重保留 + 完整播放**（`single_window_D05_F_Q2Q_camera_F_return.log`）：新 FSM 先按 `x` 切 D05 → `F` → AnyMotion 模式 → `y100` → `[AnyMotion] armed ['Q2Q_jump']` → `[AnyMotion] Q2Q_jump -> FACTORY_STAND pass=True [...]`（129 steps、max_xy .35、z_max .0121、full/task_success true）→ `x` chase → `x` free → `F` 返回；返回后重开的新 FSM CSV `gui_20261228_202748.csv` 仍为 **him_p9500_d05**（670 行），切换前 CSV `..._202706.csv` 含 `x` 后 D05 121 行；证实**同进程权重/状态保留**。
- 旧两窗口/老 FSM 路径（`--legacy-as2w`/`--anymotion-menu`）与老相机 `x`/`L3` 证据保留在 `eval/anymotion_camera_20261228/`；headless `--anymotion 100` 测试仍通过。
- 未做：真实显示器人工点击/Xvfb 下完整鼠标交互；R2+R3/L3 硬件实按（合成事件 + old Gamepad 单测；pty 键盘实测）；104 动作逐个重放（`Q2Q_jump` 已过；老 FSM 之前 104 清单/headless 已验）。

## P3 当前状态 / 注意

- 新版代码上传时间：`anymotion_single.py` / `unified_fsm.py` 20:25:57（本机 20:26），P3 已同步；tests 20:32。
- **当前 GUI PID 623222（20:21:44 启动）早于 20:25:57 上传 → 还没加载单窗口版**（它加载的是上一版 `gp.pause+子进程老窗口`）。请**关闭当前窗口后重新 `./run.sh`** 使用真正单窗口版；重启后 `F/R2+R3` 不再打开老 FSM 窗口。
- 误删日志：测试清理 `logs/gui_20261228_2*.csv` 时误删了当前会话的 `gui_20261228_202146.csv`（进程 fd 仍指向 deleted inode）；已从 `/proc/623222/fd/13` 恢复当时内容到 **`logs/gui_20261228_202146.recovered.csv`**（611 行、88 KB，至 20:33）；该会话之后的行仍在 unlinked inode，**重启后生成新 CSV**。对数据完整性影响：仅当前 20:21 会话日志的一部分未落盘，无模型/代码影响。
- 旧 `as2w_fsm` 独立窗口（`--anymotion-menu`/`--legacy-as2w`）仍可用；默认 `./run.sh` 不再使用它。
- **SIM_ONLY**；AnyMotion/老 AS2-W/老 F160 未真机放行；新 FSM 权重保留研究状态；不构成真机动作许可。

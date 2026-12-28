# unified_fsm/ — 合一模型 FSM（F160 原生环境 + 老 FSM 地形；独立版，SIM_ONLY）

## 当前版本 proprio_r1 · 2026-12-25 · SIM_ONLY

默认 HIM-P9500-D05 student_048 (D05-048；旧默认 w3l_2000 仍可 j/--model w3l_2000)，所有行走分支禁止航向保持。航向只供遥测、相机和显式复位。W3 只使用手柄映射与本体反馈，松开转向杆即 wz=0。此版本的 F160 不使用仿真接触软限位，旧 F160 楼梯回归有两项失败。请阅读 [控制审计、实机差距和已知限制](eval/proprio_r1/README.md)。

### 默认权重 = HIM-P9500-D05 student_048（D05-048；2026-12-28）
- `DEFAULT_MODEL = "him_p9500_d05"`：默认 `./run.sh` / `--model` 缺省 / `UnifiedFSM()` 默认 / HUD `[default]` 全部为 **HIM-P9500-D05 r01 joint01 student_048（D05-048；HIM342 342→16；HOLD/SIM_ONLY）**；HUD 左上 `HIM-P9500-D05 student_048  [default/SIM_ONLY/HOLD]`；`W3L_2000` 不再标 default；`[default] --model 默认 = HIM-P9500-D05 ...`、`[keys] W/默认=D05-048`。
- 旧默认 `w3l_2000` 仍可 `j` / `--model w3l_2000`；默认 lane 仍 `spawn`；九档环顺序/内容不变（当前 D05 时 D-pad↑ 下一档 = PP5 → w3L_2000…）；`x` 仍是 D05-048；`--model` 显式覆盖仍有效。
- 默认改为 D05-048 = r01 round48 中间点（r01 64 轮最终 student_064 未纳入）；HOLD/SIM_ONLY 研究非候选，不可真机；不改 D05 权重/合同/既有评估结论。
- 测试 **103 OK / 2 FAIL**（2 已知 F160 楼梯）；default 测试 OK（`DEFAULT_MODEL=him_p9500_d05 f0.model=him_p9500_d05 cli_model=him_p9500_d05 rc=0 end=(+7.63,-7.77) FACTORY_STAND`）；HUD default=D05 OK；单窗口 AnyMotion 测试仍 OK。证据 `eval/default_d05_20261228/`；详述 `../docs/default-d05-20261228.md`。
- **P3 当前 GUI PID 623222（20:21:44 启动）早于单窗口（20:25:57）与默认 D05 改动 → 需关窗重启 `./run.sh`**；重启后默认即 D05-048。

### 真正单窗口/单进程：新 FSM 内建 AnyMotion 模式（2026-12-28 最终版）
- **默认 `./run.sh` 现在只有一个 FSM 窗口/一个进程**：新 FSM 窗口 `F`/`R2+R3` → 关闭自己的 viewer → **同一进程**运行 AnyMotion 模式（旧 `as2w_fsm` 的 `Sim/FSM/LiveMotion/MotionPicker` 作为库；**老 AS2-W 1.25ms 力矩 plant**；新 FSM 风格 HUD 5 文字框 + AnyMotion 选择提示 + picker `#... [family]`；`Y+1..104+Enter` / 手柄 R2 层、`R2+L2`或`R2+R3` 播放、`R2+L3` 预览、`□100 △82 ○70 L1 103 R1 94`；相机 `C/X/L3` `follow→chase→free`）→ `F`/`Esc`/关闭 AnyMotion 窗口 → 同进程重开新 FSM viewer，**权重/位姿/lane/状态保留**（实测 D05 + Q2Q_jump pass=True 后返回仍 D05）。**不再启动老 `as2w_fsm.py` 程序/第二个窗口**；旧 exit42/run.sh 循环仅兜底。
- 新 FSM：权重九档不变；相机 `C`/`L3` `chase ↔ free`；`PS=stop`。AnyMotion 模式 `F`/`Esc` 返回（不是老 sideflip）；`C/X/L3` 相机；`Y`+编号+Enter 选动作。
- 换 plant 的边界：AnyMotion 仍只能跑老 AS2-W 1.25ms plant（v010 约束），所以 AnyMotion 期间新 FSM 暂停 F160-native 步进，返回后继续；不能在 AnyMotion 模式切新权重（返回后原权重保留）。老 FSM 独立窗口仍可 `--anymotion-menu`/`--legacy-as2w`（保留旧证据）。
- 测试 **103 OK / 2 FAIL**（2 已知 F160 楼梯；`test_anymotion_inline_entry` 改为 single-window static）；Xvfb+pty：`F`→同进程 AnyMotion（`Y100`→armed→`Q2Q_jump pass=True`、`x` chase/free、`F` 返回、新 FSM 重开）；证据 `eval/single_window_anymotion_20261228/`；详述 `../docs/single-window-anymotion-20261228.md`。
- **P3 当前 GUI PID 623222（20:21:44 启动）早于 20:25:57 上传 → 仍是上一版（暂停+老 FSM 子窗口）；关窗重启 `./run.sh` 后才是真正单窗口版**。误删的当前会话 CSV 已恢复部分到 `logs/gui_20261228_202146.recovered.csv`（611 行至 20:33；其余在 unlinked inode，重启新 CSV）。

### 一个 FSM 会话：权重 + AnyMotion 暂停/恢复 + 视角切换/跟随（2026-12-28）
- 默认 `./run.sh` 新 FSM **同一进程/会话**兼顾三件事：**权重九档**（D-pad↑/`j k l i p h y x t`）+ **AnyMotion**（`F`/`R2+R3`）+ **相机**（新窗口 `C`/`L3`：`chase ↔ free`；AnyMotion 窗口 `x`/`L3`：`follow → chase → free`，全部跟随机器人；`chase` 跟随朝向）。
- **`F`/`R2+R3` 不再退出重置**：新 FSM 暂停（`gp.pause()`、键盘不读、sim 不走，**权重/位姿/lane/相机保留**）→ 前台老 AS2-W AnyMotion 子窗口（`--unified-pad`；`[AnyMotion] Y + 1..104 + Enter …`、`Hold R2 …`、picker 标签；`x`/`L3` 相机 follow/chase/free）→ **关闭子窗口 → 新 FSM 原地恢复**（`gp.resume()`，无 reset；实测日志 `[anymotion] AnyMotion 窗口关闭 → 恢复新 FSM（权重/位姿/相机保留）`）。两个窗口短暂并存：新 FSM 冻结在后面、AnyMotion 在前台；一次只一个活动窗口/一个手柄读取者。
- 老 AnyMotion 窗口相机：`x` / 手柄 `L3`（单按；`R2+L3` 仍 AnyMotion 预览）循环 **follow（旧 az315 固定方位第三人称位置跟随，默认）→ chase（跟随机器人 yaw，−27°/−3.2）→ free（鼠标自由 + lookat 跟随）**；`[view] camera -> …` 打印；老 `[keys]`/`[pad]` 已加 `x`/`L3=视角`。新 FSM 相机 `C`/`L3`（`PS=stop`）不变。
- 不能在 AnyMotion 子窗口切新 F160-native 权重（AnyMotion 只跑老 1.25ms 力矩 plant）；老窗口仍可 `2`=v449 / `v`/`R3`=F160；关闭子窗口回到进 AnyMotion 前的**新 FSM 原权重/位姿/lane/相机**。原 exit42/marker/run.sh 循环保留为兜底。
- 测试 **103 OK / 2 FAIL**（2 仍已知 F160 楼梯；`test_anymotion_inline_entry` 更新为 pause/child/resume + 老相机 static；gamepad R2+R3；HUD ANYMOTION）；Xvfb+pty：老窗口 `x`×3 → chase/free/follow；新 FSM `F`→暂停子窗口→老 AnyMotion+`x`→chase/free/follow；终止子进程→恢复新 FSM 日志。证据 `eval/anymotion_camera_20261228/`；详述 `../docs/unified-camera-anymotion-20261228.md`。
- **P3 当前 GUI PID 609504（19:57:31 启动）** 晚于本次上传（新 FSM 19:54:22、老 FSM 19:55:45）→ **已加载全部新功能**；无需重启即可测。

### 默认 `./run.sh` 直接带 AnyMotion（F / R2+R3；像 as2w_fsm 的文字提示；2026-12-28）
- 新 FSM 默认 `./run.sh` 现在**无需任何参数**即含 AnyMotion 入口：新 FSM 窗口顶部中央 HUD 显示 **`ANYMOTION  F / R2+R3 → 老 AS2-W 窗口 (Y+1..104+Enter  R2+←/→ 选动作  R2+↑/↓ 家族  R2+L2/R3 播  R2+L3 预览)`**；终端启动打印 `[anymotion] 内建入口...`。
- 按 **键盘 `F`** 或 **手柄 `R2+R3`** → 新 FSM 关窗（sentinel+exit42）→ `run.sh` 自动开 **老 AS2-W AnyMotion 窗口**（`--unified-pad`；保留 `as2w_fsm` 原版文字提示：`[AnyMotion] Y + 1..104 + Enter | R2 + □100 △82 ○70 L1 103 R1 94 | Select=PASSIVE`、`[AnyMotion] Hold R2: ←/→ browse ↑/↓ family L3 preview L2 or R3 play`、手柄选动画面标签 `#100 ... [family]`）→ **关闭 AnyMotion 窗口自动回新 FSM**（`run.sh` 循环）。一次只运行一个窗口/一个手柄读取者，不抢手柄。
- 新窗口 R2 单按/R2+其他仍安全锁定（只 R2+R3=切 AnyMotion）；老窗口 R2 层仍 AnyMotion；`--anymotion-menu`/`--legacy-as2w`/`--anymotion 100,94,82`/`--list-anymotion` 直达保留；`AS2W_LEGACY_DIR` 可指定老 FSM。
- 注意：切换会丢弃新 FSM 当前状态（换 plant/进程；回新 FSM 是 READY 默认）；老 Anything 窗口里 `F` 仍是旧 sideflip；AnyMotion/老 FSM 仍 SIM_ONLY。
- 测试 **103 OK / 2 FAIL**（2 仍已知 F160 楼梯；新增 `test_anymotion_inline_entry`；R2+R3→anymotion、HUD 5 文字框/ANYMOTION、run.sh static marker/rc42/`--unified-pad` 均过）；Xvfb 默认 banner 无 overlay error；Xvfb+pty 按 F 实际切到老 AnyMotion 窗口（`[AnyMotion] Y + 1..104 + Enter` 等文字出现）。证据 `eval/anymotion_inline_20261228/`；详述 `../docs/anymotion-inline-20261228.md`。
- **P3 当前 GUI PID 594469（19:21:10 启动）早于上传（19:35–19:39），仍不含 inline 切换**；19:41 活跃测试中未打断 → 关窗重启 `./run.sh` 后按 F/R2+R3。默认权重/lane 未改（w3l_2000/spawn）。

### 统一手柄层（DualSense；2026-12-28；R2=AnyMotion 保留层，无冲突）

- **R2 = 唯一的 AnyMotion/legacy 层**：在 legacy AS2-W 窗口（`--anymotion-menu` / `--legacy-as2w`）按住 R2 才进 AnyMotion 组合（R2+←/→ 选动作、R2+↑/↓ 选家族、R2+L2（先按住R2再新扣L2）或 R2+R3 播放、R2+L3 预览、R2+□100 △82 ○70 L1 103 R1 94 直选）；**新 FSM 正常窗口按住 R2 = 安全锁定**（松杆、忽略所有方向/按键、L2 不 fine、不改 lane/权重/模型），不再出现 R2+←/→ 改 lane、R2+↑ 改权重、R2+△ 切 F160 的冲突。
- 基础层两窗口对齐：**R3=F160 合一**（新窗口切换/站定；legacy 同旧 FSM）、**△=getup**（新窗口 V12，仅 READY/PASSIVE/FACTORY_STAND；行走忽略；legacy 老 S8）、**○=站定、×/PS=松杆(停)、Select=PASSIVE、Start=重置、L2=精细×0.4、□=平地合一（新 v454 / legacy v449）**；新窗口 **L3=切换视角**（原 PS 相机移此）；L1/R1 与 D-pad←/→=lane、D-pad↑=权重7档、D-pad↓=spawn（legacy 自动 `--unified-pad` 时这些基础 D-pad/L1/R1 无动作，避免误触旧空翻/jump；旧 FSM 单独启动默认不变）。
- 新 FSM 正常窗口没有 getup 的旧 R2 层；AnyMotion 仍只能在 legacy 窗口播（plant 不同）；旧 FSM 自动收到 `--unified-pad`。
- 测试 **98 OK / 2 FAIL**（2 仍为已知 F160 楼梯；新增 `gamepad R2 safe-lock` 报告，mapping/static/pad actions 更新：△getup、R3 F160、L3 camera、PS stop；旧 FSM `tests/test_gamepad_unit.py` 增 unified guest 用例通过）。详表 `../docs/gamepad-unified-20261228.md`、证据 `eval/gamepad_unified_20261228/`。
- **默认 `run.sh`**：新 FSM `./run.sh` 默认即统一手柄层（无需参数；默认权重/lane 未改：`w3l_2000`/`spawn`；D04 用 `y` 或 `--model him_p9500_d04`）；老 FSM `./run.sh` 也默认统一层（`--unified-pad` 默认 ON；`--legacy-pad` 回退旧空翻/D-pad）；legacy 入口自动 `--unified-pad`。
- **P3 当前 GUI PID 540523（17:27:33 启动）已加载统一手柄层**（`gamepad.py` mtime 17:09:16 < 启动；CSV `gui_20261228_172735.csv` 活跃）；上一 PID 519139 已退出。

### 集成老 as2w_fsm 的 AnyMotion + 合一模型（legacy AS2-W 模式；2026-12-28）

- **正常新 FSM 模式不变**（F160-native + W3/A500/HIM + V12 + HUD）；AnyMotion（release v010）与老 FSM 的 **v449/F160 合一模型** 必须跑在老 **AS2-W 1.25 ms 力矩 plant** 上（`anymotion_fsm.LiveMotion` 断言），故在新 FSM 入口增加 legacy 模式，直接使用老 `as2w_fsm` 引擎（同仓库/同机 `/home/robot/as2w_fsm`；`AS2W_LEGACY_DIR` 可指定）：
  - `./run.sh --legacy-as2w`：老 AS2-W 窗口：**`2`=v449 合一模型、`v`/`R3`=F160 合一模型（`8`站定）** + AnyMotion 菜单（`Y`+编号+`Enter`；手柄 `R2`+方向选动作、`L2`/`R3` 确认；单按 R3 仍 F160；`R2+□100 △82 ○70 L1 103 R1 94`；`L3` 预览）。
  - `./run.sh --anymotion-menu`：老窗口，直接 AnyMotion 浏览/播放；`./run.sh --anymotion 100,94,82`：无窗口连续回放；`./run.sh --list-anymotion`：104 编号。
  - 其余参数转发老 FSM（`--no-gamepad`/`--headless`/`--script` 等）。AnyMotion 可从 FACTORY_STAND 或 v449 FLATWALK 请求（行走中会刹停→站定→播放→回 FS）；F160WALK 中先 `8` 或 `2`。老 FSM 的旧键位/旧 S8 起身/旧 plant 保持原样（不要用新 FSM 的 D-pad↑/`h`/V12 键位去套老窗口）。
- 老 FSM 的 AnyMotion 改动与资产已随本次提交：`as2w_fsm.py`、`anymotion_fsm.py`、`anymotion_pad.py`、`tools/anymotion_core.py`、`assets/anymotion/`（release_v010.onnx 31 MB、104 reference、clip 清单/DualSense 文档）、`eval/anymotion_live_20261227/`、`eval/dualsense*_20261228/`、`tests/test_anymotion_*.py`。
- 新增测试 `test_legacy_as2w_wrapper`：`--list-anymotion` 104；`--anymotion 100`→`Q2Q_jump -> FACTORY_STAND pass=True`；`--legacy-as2w --headless` v449 `FLATWALK→FS` 与 F160 `F160WALK→FS`；Xvfb 窗口 dispatch 烟测通过。**综合测试 95 OK / 2 FAIL**（2 仍为原有 F160 lab+10°/flightB 楼梯；新增 2 条 legacy 报告）。证据 `eval/legacy_anymotion/`；详述 `../docs/legacy-as2w-anymotion-20261228.md`。
- 说明：新 FSM 正常窗口里的 `v449`/`f160` 是 F160-native plant 版本；legacy 窗口里是旧 AS2-W plant 版本，两套物理不同。**SIM_ONLY，未真机放行。**

### 起身 = AS2W_RL_V12（2026-12-28；替换 S8 fast，SIM_ONLY）

- **GETUP 已从 S8 fast 换成用户提供的 `AS2W_RL_v12_SIM rc2`**（`selected.pt` 82→12 残差策略 + `righting.py` phases FOLD/SIDE/RIGHT1–3/RISE/SETTLE/HOLD + `compliance.npz`/`policy_v10.npz` + 800 Hz 本地环 `control12_fsm.cpp/.so`，25 Hz 策略×32×1.25 ms；20 s、retry≤2、lag=10 ms）。
- **跑在 FSM 自己的 F160 世界与当前 lane 地形**（`control12_fsm.cpp` 改加载 `env/world_f160.xml`/`--world`，非 wide.xml；qpos/qvel 从当前 FSM 注入；`V12_WIDE_COMPAT=1` 仅用于对拍原 `v12_A.csv` 行0–3：6.52/6.28/14.20/15.32 s 完全一致）。
- 成功 `stable>=50`（2 s HOLD）→ `FACTORY_STAND`；保护/耗尽/20 s → `PASSIVE`；`u`/`8` 重试。**READY 或已站立 FS 且 up>.90 按 `u` 不再折叠，直接 `FACTORY_STAND`**（V12 phase 0=FOLD 不适合站立起点）。自动起身 guard→PASSIVE→V12、FS 15 ticks、重接权重逻辑不变。
- 新增 `v12_getup.py`、`rc2_v12/`（原包完整 zip 在 `eval/v12_getup/`）；S8 文件归档，`verify_adapt.py` → `verify_adapt_s8_legacy.py`；新增 **`verify_v12.py` 5/5 PASS**（flat roll150/180 14.32 s；ctrl_200 9.64 s；lab 6.44 s；wide A500 14.40 s；全部 FS 15 ticks + 重接，peak .771–.916、speed 2.20–4.29、wheel 5.38–7.19、over 0–.0056、retry 0）。
- 测试 **91 OK / 2 FAIL**（2 FAIL 仍为原有 F160 lab+10°/flightB 楼梯；S8 getup 测试换成 V12：READY upright、PASSIVE→u 6.28 s、8 启动/0 取消、CLI、auto roll150 14.32 s/ctrl_200 9.64 s/lab 6.44 s、W3 重接、FS 按 k、F160 唤醒）；`eval/v12_getup/`。
- **V12 仍 SIM_ONLY、未真机放行**：REPORT 1920 例站稳 85.26%、硬保护 217、11 cm 台阶 114/217；FSM 仅跑集成矩阵 5 例+测试，不等于全矩阵；详见 `../docs/v12-getup-20261228.md`。
- 历史 `verify_adapt.py 27/27`、`eval/s8_*` 属旧 S8，已归档不适用于 V12。

### 自动起身后重新接入权重（2026-12-25 增量，SIM_ONLY）

`proprio_r1+post_getup_reattach`：**自动起身成功 → FACTORY_STAND 后，把摔倒前的行走权重重新接入**（无需 R/lane；pilot 历史/EMA/last_action 清空；不重置位姿/lane）。
- 非 F160（w3l_2000 / w3l_3500 / W2 / v454 / v449）：FACTORY_STAND 稳定 15 ticks（0.30 s）自动重接原权重；若摇杆已在推（|stick|>0.05）则立即响应（零杆实测安全：<5 mm/2 s）。
- F160 直连：零杆会前移（0.47 m/s），**不自动进入**；停在 FACTORY_STAND，前进摇杆（stick[0]>0.02）才唤醒 F160WALK。
- FS 窗口按 `j/k/2/b/m/n/v` = 直接切到所选权重并进入行走；`0`/Select 取消；手动 `u`/`8` 起身不 arm 自动重接；普通 STAND 仍须 R/READY；每次 reset 至多一次自动起身（`auto_used` 不复位）。
- 仅对 guard 自动起身（`guard settled`）且摔倒前在行走态生效；`resume_model` 记录；自动起身失败/STOP 不 arm；R/lane 清空。
- 保留另一个 agent 的 `proprio_r1` 基线（86 OK/2 FAIL）；未纳入本地工作区未文档化的 wheel-free r2 试改（会让 5 项旧测试回归）。
- 测试 **91 OK / 2 FAIL**（+3 post-getup 检查 +2（轮限幅合同 / HUD）；2 FAIL 为已知 F160 lab+10°/flightB 楼梯，未放宽；A500 接入复用既有测试，不增报告行）；`verify_v12.py` 5/5 PASS（V12 自动起身→FS→重接；旧 `verify_adapt.py` 27/27 属 S8 已归档）；`tests/test_proprio.py` 仍 PASS。
- 证据：`eval/post_getup_reattach/`；详述 `../docs/post-getup-reattach-20261225.md`；P3 GUI 默认 W3 重启 log `logs/gui_20261225_103224.csv`。

### 权重切换（键盘 / 手柄 D-pad ↑；2026-12-28 D05 更新）

- **默认启动权重 = `him_p9500_d05`（HIM-P9500-D05 r01 joint01 student_048 / D05-048；2026-12-28 起）**（`./run.sh` 无 `--model`；`DEFAULT_MODEL="him_p9500_d05"`；`W` / `FLATWALK` 用当前模型；HUD `[default/SIM_ONLY/HOLD]`；HOLD/SIM_ONLY 研究权重，不可真机）。旧默认 `w3l_2000` 仍 `j` / `--model w3l_2000`；`--model` 显式指定可覆盖；默认 lane 仍 `spawn`。详见 `../docs/default-d05-20261228.md`。
- **九档**：`w3l_2000`（旧默认 2026-12-25，ONNX `2a3d1023…`）→ `w3l_3500`（`bc5edeed…`）→ `w3l_4000`（r05 部署候选，`fa9a9491…` / model `d74ef955…`）→ `w3l_7000`（r07 `w3N_7000` 低速楼梯研究，`e0a94a81…`）→ **`r09a_500`（A500 = r09A `w3Q_500` 恢复 Stage A，`ae525a6f…` / model `50e0c227…`）** → **`him_p9500_dag2`（HIM-P9500-D01-dag2：P1_500 HIMLoco + P9500 蒸馏，`a3d905fe…` / PT `5767051d…`，HIM342 342→16，NO-CLAMP）** → **`him_p9500_d04`（HIM-P9500-D04 joint01 student_032 原始第32轮权重，非 avg；`0a7eb835…` / PT `928276c6…`，HIM342 同合同，NO-CLAMP；HOLD/SIM_ONLY，用户当前首选真机候选但暂不建议真机）** → **`him_p9500_d05`（HIM-P9500-D05 r01 joint01 student_048：D04 配方+下坡转向课程；round48 中间点，非最终 064；66fcab56…；HIM342 同合同 NO-CLAMP；HOLD/SIM_ONLY）** → **`him_d04_pp5`（HIM-D04-032-PP5 复合控制器：s032 + D01 dag2 + D03 ppo_0100 + 原样 `pp5.py`；共享历史/实际动作回填；NO-CLAMP；HOLD/SIM_ONLY，研究非候选）**。
- **手柄 `D-pad ↑` = 九档循环**：`w3l_2000 → w3l_3500 → w3l_4000 → w3l_7000 → A500 → HIM-P9500-D01 → HIM-P9500-D04-032 → HIM-P9500-D05-048 → HIM-D04-032-PP5 → w3l_2000`；当前是其它模型（v454/F160/W2）时按一次 → `w3l_2000`。从 D04-032 再按一下是 D05-048，再按是 PP5。
- **键盘**：`j`=w3L_2000、`k`=w3L_3500、`l`=w3L_4000、`i`=w3L_7000、**`p`=A500**、**`h`=HIM-P9500-D01-dag2**、**`y`=HIM-P9500-D04 student_032**、**`x`=HIM-P9500-D05 student_048**、**`t`=HIM-D04-032-PP5**；CLI `--model w3l_2000|w3l_3500|w3l_4000|w3l_7000|r09a_500|him_p9500_dag2|him_p9500_d04|him_p9500_d05|him_d04_pp5`，`--policy-r09a-500`、`--policy-him-p9500`、`--policy-him-d04`、`--policy-him-d05`、`--policy-him-d03`、`--him-fwd-max`（默认 .80，D01/D04/D05/PP5 共用）；也接受别名 `a500`/`w3q_500`/`him_p9500`/`p9500`/`dag2`/`d04`/`student_032`/`d05`/`student_048`/`pp5`/`d04_pp5`。
- **轮限幅按模型隔离（必须匹配训练合同）**：
  - `w3l_2000/3500/4000`（r05）与 legacy/F160：`actuator_ctrllimited=True, ctrlrange=±12 rad/s`；
  - **`w3l_7000`（r07）、`r09a_500`（r09A）、`him_p9500_dag2`（HIM-D01）、`him_p9500_d04`（HIM-D04-032）、`him_p9500_d05`（HIM-D05-048）与 `him_d04_pp5`（PP5）：NO-CLAMP**，`ctrllimited=False, ctrlrange=±1000`（动作 clip ±100 → 轮目标 10*a 上限 ±1000；r07/r09 world 均 `7b609ff6…`）；
  - `_set_wheel_limit` 在 `_enter_walk` 按模型设置、`reset_lane` 回默认 ±12；切换往返逐项测试通过（2000/3500/4000/7000/A500/HIM-D01/HIM-D04/HIM-D05/PP5）。
- **A500（r09A_500 = w3Q_500）**：w3_r09 Stage A（init w3N_7500、anchor 4000 掩码、LANE_W_R09A、LSS+Q2+R09；Q3/Q4 off；no-clamp）。**HOLD=[]**；A108 **108/108**（.32 n10 12/12）、B **108/108**、flat **179**、stairs **12/12**、lab/long 24/24、slope fwd 173/iso 47；**旧门 formal 未过 strict 6 / gait 7**、four_leg **1/10**、down_08/12/16 **24/24 摔**、down_fwd 0/6、slope rev 2/192、current lane_min .34395；**Stage A 硬项 9 过/7 未过、Stage B 门禁未过 → 研究权重、非候选、不晋级**；r09 基线仍 w3N_7500；**4000 `aa132ac1…` 部署包不变**。烟测：flat 满 W 3 s→FS x 6.356（no-clamp ±1000，max|c| 8.607）；lab --slow→F160WALK z .933→FS z .916 up .976；wide→FS z .777；stones→FS z .655 up 1.0。详见 `../docs/r09a-500-20261226.md`、`models/r09a_500/README.md`、`eval/r09a_500/`。
- **HIM-P9500-D05 student_048（`x` / `--model him_p9500_d05` / D-pad↑ 第8档）**：来源 P3 `d05-20261228/r01/joint01/student_048.onnx`（66fcab56…；PT 8f971b6e…；runtime b4a9dc36…；`training_contract 41b36f82…`；parent D03 efef337a…/019d7961…；critic stale）。D05 = D04 配方 + **下坡转向课程**（79 下坡 env，36 转向，−10/-15/-20° 各 12，峰 .35–1.0 rad/s）；**r01 已跑完 64 轮（END 19:08，complete_training true）**；**048 是 round48 中间点**，最终 `student_064` 也在 P3（未加入；高姿态 158/早停 2/平地 80/推扰 37/下坡 68 退化）。合同 `actual_runtime_flags` 与 D04 逐项相等、NO-CLAMP ±1000、满W vx .80、vy±.40、wz±1.0、z slow .40、`--policy-him-d05`。P3 STATUS：零速 45.00/前 .8 44.77/倒 .8 44.76 cm，高姿态 **160/160**、早停 **0/160**、跟踪 88/160、平地综合 88/160、短上 95/96、长上 40/48、短下 96/96、长下 48/48、上坡 72/72、**下坡 71/72**、**推扰 40/48**、初倾 24/24；较 D04 下坡 66→71、推扰 32→40。FSM 烟测：flat 满 W 3s dx+2.55、vx_med .94、up .999、**z_med .362（偏低；与 Isaac 高姿态 160 有 sim2sim 差异，留观，不作高姿态平地候选）**；flat 2.5s z_med .362 dx 2.08；CLI flat→FS x 7.63 z .45；lab --slow→FS z .92 up .96；wide 满 W→FS z .94 up .95 稳（D04 在此摔）。**HOLD/SIM_ONLY 研究非候选/不可真机**；不替换 D04/PP5/032/交付包。详见 `../docs/him-p9500-d05-student048-20261228.md`、`models/him_p9500_d05/README.md`、`eval/him_p9500_d05/`。
- **HIM-D04-032-PP5（`t` / `--model him_d04_pp5` / D-pad↑ 第8档）**：**复合控制器**（不是单 ONNX）：`high=D04 student_032`（0a7eb835…）+ `stable=D01 dag2`（a3d905fe…）+ `slow=D03 ppo_0100`（019d7961…）+ 原样 `pp5.py`（19d95955…）；三模型共享同一 342 历史（`d04.obs`），实际融合动作回填；HIM342 合同/NO-CLAMP ±1000；满 W vx .80、vy±.40、wz±1.0、z slow .40。原包 README（360 局）：mesh 212→**340/360**、GUI 209→**349/360**；跌倒 51→0 / 38→0；两段下坡转向 8/16→16/16、1/16→16/16；高度波动 19.60→4.90 cm / 18.69→4.36 cm；连续上梯平台下坡转向 0/16→12/16 / 16/16；上梯 32/48→48/48；零杆 10s 漂移 126→3.78 mm / 118.8→1.89 mm；**未解决：短梯轮速连续越线 78/360、腿目标越界、上梯姿态仍低（长梯≈34.5–34.7 cm < 官方≈39）、坡上让高、转向变柔、反向下坡仅 12/16**；旧四级 111→110/112；critic 未重训。**HOLD/SIM_ONLY 研究非候选/不可真机**。FSM 烟测：flat 满W 3s→z_med .453/dx+2.53/vx_med .88（同 D04 平地）；flat 2s+零杆 1.5s zero_dx .109 m；lab --slow→FS z .86；**wide 满W 4s→FS z .94 up .94 稳（同 world D04 在此摔）**；共享 history/3-agent 断言通过。详见 `../docs/him-d04-pp5-20261228.md`、`models/him_d04_pp5/README.md`、`rc2_pp5/README.md`、`eval/pp5/`。
- **HIM-P9500-D04 student_032（`y` / `--model him_p9500_d04` / D-pad↑ 第7档）**：用户当前唯一首选真机候选，**原始 round32 权重（非 avg_032）**；`0a7eb835…`/PT `928276c6…`；HIM342 合同与 D01 dag2 相同（仅权重/policy_id 不同；342→16、实测轮 dq、leg .25/wheel 10/alpha 1.0、**NO-CLAMP ±1000**、满 W vx .80、vy±.40、wz±1.0、z slow .40、无 heading/gait/teacher）。用户复核：平地高度 160/160、髋 160/160、跟踪 88/160、固定平地早停 **2**、短楼梯 96/96、长楼梯 **40/48**、实景 48/48、新起点 63/64、楼梯 PD 峰 **46.23 Nm**、下坡 66/72、推扰 32/48。**HOLD / SIM_ONLY / 暂不建议真机**：高速平地固定回放仍有 2 次早停；推扰 32/48、过渡姿态门未过；部署前必须 HIM342 逐拍对齐、**不能沿用 P9500 控制配置**；critic stale；长训继续（不替换 32）。FSM 烟测：flat 满 W 3 s→FS（x 7.40；up 1.0；**z_med .453 高姿态**；dx +2.53；vx_med .88）；lab --slow 8 s→FS（z .89 up .96）；**wide 满 W 4 s→FS→PASSIVE（摔，同 D01）**。详见 `../docs/him-p9500-d04-student032-20261228.md`、`models/him_p9500_d04/README.md`、`eval/him_p9500_d04/`。
- **HIM-P9500-D01-dag2（`h` / `--model him_p9500_dag2` / D-pad↑ 第6档）**：P1_500 HIMLoco + P9500 教师 BC+两轮 DAgger（163.8 万样本）；**原始 HIM342 单 342→16 网络**（内嵌命令盲估计器+actor+Head24；不加载 P9500/phase/gait clock/heading）；实测轮 dq×.05、q−q0 轮槽0、leg .25/wheel 10/alpha 1.0/无 cap/soft、腿 55/2 轮 0/2、**NO-CLAMP ±1000**。FSM 指令：满 W→vx **0.80**、S→−.80、A/D→vy ±.40、Q/E→wz ±1.00、`z` slow→**0.40**。Isaac 同条件：平地早停 3/162、上楼 32/32、下楼 32/32、上坡 7/24、下坡 24/24；独立 ONNX 0.40 楼 61/64、0.75 楼 64/64、0.40 坡 40/48、0.75 坡 44/48、长程平地 0/64 早停。已知：0.8 实测≈0.60（FSM 烟测≈.78）、wz .9→≈.62、15°/20° 上坡未按时、上楼根高≈.352/下楼≈.311（深蹲）、下楼小腿接触峰≈2317 N 待定位；critic 未拟合；**SIM_ONLY 研究非候选/未真机放行**。FSM 烟测：flat 满 W 3 s→FS（x 7.16；up .997；z_end .35 低姿态）；lab --slow 8 s→FS（z .973 up .979）；**wide 满 W 4 s→FS 后 PASSIVE（摔）**，先测 flat/lab slow。详见 `../docs/him-p9500-dag2-20261228.md`、`models/him_p9500_dag2/README.md`、`eval/him_p9500_dag2/`。
- **w3L_7000（r07，`i`）**：低速上台阶专精：A108/B 108/108、stairs 12、lab/long 30/30、slope 171、flat 177；旧门未过 strict6/gait6、下台阶 8/12/16 24/24 摔、four_leg 0/10、fwd0.8 0/12；**研究、非候选**；详见 `../docs/w3l-7000-hud-20261225.md`。
- **w3L_4000（`l`）**：r05 部署候选（±12）：flat 179、A108 105、B 99、slope 165、probe 180/480；旧门未过 strict7/gait11/long23、four_leg 0/10、fwd0.8 0/6、下台阶 8/12/16 24/24 摔；**部署仍以 4000 包为准**。
- **HUD（MuJoCo `Handle.set_texts`）**：左上大字 `MODEL`（`W3L_2000 [default]` / `W3L_3500` / `W3L_4000 [deploy cand.]` / `W3N_7000 [r07 no-clamp]` / **`A500 [r09A w3Q no-clamp]`** / **`HIM-P9500-D01-dag2 [SIM_ONLY]`** / **`HIM-P9500-D04 student_032 [SIM_ONLY/HOLD]`** / **`HIM-P9500-D05 student_048 [SIM_ONLY/HOLD]`** / **`HIM-D04-032-PP5 [SIM_ONLY/HOLD]`** / `v454 [K1012]` / `F160 direct`），右上 `STATE / LANE`，左下 `SWITCH j=2000 k=3500 l=4000 i=7000 p=A500 h=HIM-D01 y=D04-032 x=D05-048 t=PP5 | D-pad up = cycle`（自动起身窗口显示 `re-attach armed -> model`），右下 `cmd/up/z/t`；切模型/状态当拍更新（实拍 `eval/w3l_7000/hud_live_20261225_lab.png` 显示 `MODEL W3L_4000 [deploy cand.]`）；测试 `test_hud_overlay` 通过。
- 其它手柄键不变：`□`=v454、`△`=F160（F160WALK 再按=站定）、`○`=站定、`×`=松杆、`Select`=PASSIVE、`Start`=重置当前 lane、`L1/R1` 与 `D-pad ←/→`=lane、`D-pad ↓`=spawn、`PS`=视角、`L2`=精细；`D-pad ↑` 原“重置当前 lane”已并入 `Start`（重置仍可用 Start / 键盘 R）。
- 测试：`test_w3_models` / `test_gamepad` / `test_hud_overlay` / `test_him_p9500_model` 覆盖 6 档键位、CLI（2000/3500/4000/7000/A500/HIM-P9500 flat 满 W→FS）、D-pad↑ 六档循环、轮限幅往返（HIM NO-CLAMP ±1000）、HUD 标签与 `h=HIM-P9500` 提示、HIM 指令包线/slow/pilot reset/flat+lab smoke；**综合 103 OK / 2 FAIL**（2 为已知 F160 lab+10°/flightB 楼梯，未放宽；新增 inline AnyMotion 1 条 + R2+R3/HUD 更新；D05/PP5/D04/legacy/统一手柄报告已含）。
- 自动起身后的 FS 窗口（`resume_after_getup`）也允许 `j/k/l/i/p` / D-pad↑ 切权重并立即重接；普通 FACTORY_STAND 仍须 R/READY。

P3 原场景仍用 ./run.sh 启动。原 flat 前方约 4.2 m 有障碍柱。长距离直行请使用独立平地，下列命令生成仅含机器人与地面的副本，沿用原机器人及地面参数。

```bash
cd /home/robot/unified_fsm
./run.sh --lane flat --world /home/robot/fsm_proprio_r1/evidence/flat_only.xml
```

在其他目录可用训练环境 Python 执行 python tests/flat_proprio.py --write-world /tmp/as2w_plain.xml，随后指定 --world /tmp/as2w_plain.xml。请使用新路径，脚本不会覆盖已有文件。

## 旧版本记录

以下历史启动参数、航向辅助和测试分数不适用于 proprio_r1。

> **v14（2026-12-25：基础权重换成 W3.2-long `w3L_2000`，`j`/`k` 切换）**：`DEFAULT_MODEL = "w3l_2000"`（W3.2-long it2000，均衡首选；`models/w3l_2000/policy.onnx` SHA `2a3d1023…`；`model_2000.pt` `c90db600…`）；新增 **`w3L_3500`**（`k` / `--model w3l_3500`；`bc5edeed…`）。W3 与 W2 **同合同**（obs 342=6×57、no memory、leg .25/wheel 10、clip100、50/200Hz、kp55/kd2、轮 kd2；已核对 `w3_env.py`/`w2_3_env.py` 与 `W2Pilot` 一致）→ 复用 `W2Pilot` + SHA 校验。**按键：`j`=w3L_2000、`k`=w3L_3500**（READY/行走中可切；`2`/□=v454、`b`=ctrl_200、`m`=c2_50、`n`=soup75、`v`/△=F160 不变；手柄无空闲键，W3 用键盘 j/k 或 `--model`）。**W3 指令包线**：full W→vx **0.70**、full S→−0.70、A/D→vy ±0.40、Q/E→wz ±0.90（`--w3-fwd-max` 默认 .70；`z` 慢速→0.35；**上梯按 z**）。默认 `./run.sh` 无 `--model` = w3L_2000；`W`/`FLATWALK` 用当前模型。**测试 88 OK / 0 FAIL**（+2 W3：default/CLI、j/k 切换 + 两 W3 flat full-W 3 s→FS；原 ctrl_200/v454/F160/S8 auto/static 全过）。烟测：W3L_2000 flat full W→FS x+6.51；wide full W→FS z .775；W3L_3500 stones full W→FS z .653；**lab 满 W(0.70) 会摔**（t=8 GETUP→PASSIVE），**lab `--slow`(0.35) 上平台→FS z .930**。P3 GUI 默认 W3 重启 PID 1610438（`--lane lab`；log `logs/gui_20261225_092722.csv`；0 error）。W3 两包均 **checkpoint-only 候选、非最终验收、SIM_ONLY 不可真机**（w3L_2000 旧门 failed strict,gait、四腿 9/10；w3L_3500 另有 long/strict/slope/outside、current rough_stones .271）。旧 `as2w_fsm` 未动；S8 fast 起身不变。详见 `docs/unified-fsm-w3-models-20261225.md`、`eval/w3_delivery_20261225/`。
> **v13（2026-12-24 晚4：起身逻辑换成 S8_live_audit/fast 候选）**：按交付 `S8_live_audit/fast`（`fast.hpp` SHA `6bb0684d…`；`NOTES.md`/`README.md`/`matrix.py`/`drive.py`；原 `getup.hpp` `2c1b443e…` 保存为 `getup_s8_2c1b443e.hpp`）替换新 `unified_fsm` 起身：`getup.hpp`=fast.hpp；新增 **`s8_fast_drive.py`**（`drive.py` 本地保护 port：800 Hz 限幅 30/30/40/4 Nm、斜率 1.5/0.35、参考限速 1.75 rad/s、关节限位推离、轮阻尼 -.55v、膝卸载 14 Nm/1 Nm步、invalid/speed/power/oscillation/limit latch）；`_step_getup` 实现 **READY/腹趴 fast 路径** = fast.hpp 50 Hz Output → FastDrive（**不调用 fast.hpp 的 torque()**）+ matrix 的膝卸载窗口（≤200 ms，100/5，lo+.16）+ 静载补偿（CONFIRM offset → SOFTEN/HOLD）；**背面/侧面/仍运动摔倒** 先走 `f160_roll` 预处理，再 fast.hpp S8 用 f160_ref+旧 torque limiter（保留原 27/27 恢复；FastDrive 严格 limit latch 在 Roll→S8 瞬态会误触发，故该路径不用 Drive；**混合方案，已在 `_step_getup` 注释/S8_FAST_README.md 写明**）；entry 已越限时自动启用 initial envelope（防 step0 limit）。**未在 FSM 内加人工延迟队列**（FSM 零延迟；handoff 的 8–10 ms 延迟队列留在 matrix.py）。默认权重仍 **ctrl_200**；S8 键/自动策略不变；旧 `as2w_fsm` 仍 base `getup.hpp` 未动。
> **复验（P3）**：READY→u：CAPTURE .42→CONFIRM 1.0→SOFTEN 1.56→HOLD→FS（peak .167/speed 1.39/over 0/clip 0）；PASSIVE 2.2 s→u：UNLOAD 2.22→CAPTURE 2.3→FOLD 2.7→RISE 3.58→CONFIRM 4.74→SOFTEN 5.18→HOLD 5.74→FS z .450（peak .221/speed 1.74/over .00814/unload True）；手动 roll 60–180° **5/5**；自动 roll+pitch **27/27** + CANCEL OK（peak .5717/speed 3.73/over max .00210/clip 0）；自然两摔自动：ctrl_200 flat（t=1.32 摔）→FS z .417（peak .548/speed 3.40/over 0）；v454 lab（t=2.96 摔）→`CAPTURE>FOLD>BRACE>CENTER>RISE>CONFIRM>SOFTEN>HOLD`→FS z .444（**peak .5/speed 5.70/over .00323/clip 618**）；全测 **88 OK / 0 FAIL**；handoff `verify.py`：main 165/165、unseen 42/42、base 4/6、extra 6/12、boundary 7/12、extended 1/6。**候选仅 SIM_ONLY、README 明示验收未通过、不可真机**；8–10 ms 延迟队列验证属 handoff matrix.py；FSM 零延迟结果不等价。P3 GUI 重启 PID 1144789（log `logs/gui_20261224_205459.csv`，0 error；banner `u/自动=S8 fast 起身`）。详见 `S8_FAST_README.md`、`eval/s8_fast_live_audit/`。
> **v12（2026-12-24 晚3：默认行走权重改为 `ctrl_200`）**：`DEFAULT_MODEL = "ctrl_200"`。**`./run.sh` 不带 `--model` 现在默认 W2.5 S1 对照臂 stage-200（`models/w2_ctrl_200/policy.onnx`，SHA `6526562a…2fa3`，`model.pt` `28eed976…9cd9`；W2 合同；SIM_ONLY 研究权重、非候选）**；`W` 从 READY 起步用当前模型（=ctrl_200）；`--script "FLATWALK:…"` 也用当前模型（ctrl_200）；`--model` 默认 ctrl_200，help/banner 已改（`[default]` 行 + `W/默认=ctrl_200`）。要回 v454：按 `2`/□ 或 `--model v454`（K1012 m120 deploy `f4e580e7…`）；`b`=ctrl_200、`m`=c2_50、`n`=soup75、`v`=F160、`--model v454_old`/`v449` 仍可用。**S8 起身不变**（`u` / PASSIVE 时 `8`/`O` / guard 自动；`getup.hpp` `2c1b443e…` + `f160_roll.py`）。**测试 86 OK / 0 FAIL**（+1：`DEFAULT_MODEL=ctrl_200`、fresh `UnifiedFSM` model=ctrl_200、CLI 不带 `--model` 的 `FLATWALK:3.0` 以 model=ctrl_200 走到 FS x=+5.73；ctrl_200 CLI smoke 仍通过）；P3 GUI 以 **不带 `--model`** 重启：PID **991937**（`--lane lab`；log `logs/gui_20261224_191119.csv`；0 error；banner `[default] --model 默认 = ctrl_200`）。旧 `as2w_fsm` 未改。
> **v11（2026-12-24 晚2：F160 摔倒自动起身适配第一版已合入并启用）**：在 v10 的 S8 GETUP 上合入适配包 `F160_S8_SIM_ADAPT.zip`（交接 `F160_HANDOFF.md`；P3 原验证目录 `/home/robot/f160_s8_adapt`；本仓库已同步 `unified_fsm/` 并由 `/home/robot/unified_fsm/` 覆盖运行）。新增 **`f160_roll.py`**（背面/侧面翻正预处理：BRAKE→GATHER→BRACE_F0/F1/F2→CENTER_F；复用 S8 `Output::torque` 保护；背面不直接进 S8；最多 22.4 s；失败/镜像重试）与 **自动起身**：仅倾倒 guard→PASSIVE 后，等待 **≥60 帧（1.2 s）** 并在 4 s 内检测到 腿速<1.7、轮速<4、机身角速率<1 时自动 `GETUP`；每次 reset 至多一次自动尝试；等待期间 `u`/`8` 不绕过等待；**`0`/Select 取消自动**（保持 PASSIVE）；S8 STOP 后可手动 `u`/`8` 重试。**`u`/`8` 手动起身仍可用**（走同一个 Roll 预处理；READY 站定/腹趴对照不变）。**GETUP 内髋幅改 ±0.10 rad**（解决 F160 站直后 ±0.15 误差>0.14 反复确认；仅 GETUP；FACTORY_STAND 仍原 200/4 与 ±0.15 站姿）；后大腿下限对齐模型 −1.30；沿用输入裁剪并记录原始越界；新增 `[F160_METRICS] {peak,speed,over,clip,steps}`（仅 GETUP）。F160 plant 仍不变（仅 GETUP dt 1.25 ms + qfrc 旁路，离开恢复）。
> **独立复验（P3）**：`verify_adapt.py` → `CANCEL OK` + **27/27** 正负 roll 60–180° × pitch 0/±25° 全部自动进 FACTORY_STAND 并再保持 1 s（`enter==1`、首次 GETUP ≥1.2 s）；27 例峰值力矩比例 **57.17%**、最大腿速 **3.73 rad/s**、**15 例**轻微原始关节角越界（最大 **0.00210 rad**）、`clip` 全 0；`probe_s8_falls.py` 手动 roll **5/5**（60–180°：BRAKE→GATHER→BRACE→CENTER→S8→HOLD→FS）；`probe_fall_recovery.py` / `probe_auto.py` 自然摔倒（ctrl_200 flat 满 W+右转 0.8，t=1.32 s 摔倒；v454 lab 满 W 冲楼梯，t=2.96 s 摔倒）→ guard 自动 → **FACTORY_STAND**（z .407/.408, up 1.000）；`probe_new_s8.py` READY/腹趴对照通过（HOLD 2.6 s / 8.26 s）。**测试 85 OK / 0 FAIL**（+3 `test_s8_auto_fall`：roll150+pitch25 自动恢复；自然两摔自动恢复；`0` 取消 + 手动 u 经 Roll 恢复）。**仍未真机放行**：15/27 原始角度越界 0.0021 rad、自动楼梯例 0.00464 rad、腹趴对照 0.00814 rad；峰值 57.17%/3.73 rad/s；未重测旧 S8 全量随机/强推库；仅 SIM_ONLY。P3 备份 `/home/robot/unified_fsm_pre_s8f160_adapt_20261224.tar.gz`；GUI 重启 PID 951915（`--model ctrl_200 --lane lab`；log `logs/gui_20261224_190104.csv`；0 error）。旧 `as2w_fsm` S8 不变。
> **v10（2026-12-24 晚：新 `unified_fsm` 的 S8 起身已适配并启用 —— 在 F160 plant 上验证通过）**：新增 **`u` = 起身（S8 统一起身）**；`PASSIVE` 时按 **`8`/`O`/`○`** 也进入 S8 GETUP；脚本状态 `GETUP`（`request("GETUP")`）。流程：CAPTURE→(FOLD/BRACE/UNTANGLE)→RISE→CONFIRM→SOFTEN→HOLD(50/2) → 稳定 2.0 s → **FACTORY_STAND**（自动）；最多重试 2 次；41 s STOP → **PASSIVE**；`0` 取消/被动、`R`/lane 重置、`2`/`v`/`b`… 可在 GETUP 中切换（自动恢复 F160 plant）。**S8 验证就在新 FSM 的 F160 plant 上**：F160 选项/质量/armature/frictionloss 全不变（implicitfast/elliptic/impratio10、armature .01、frictionloss .5/.15、27.512 kg），仅 GETUP 期间 `dt` 5 ms→**1.25 ms**（800 Hz 内环，16 子步）且 F160 执行器临时旁路，`qfrc_applied = S8.torque(j,q,dq)`（58% 力矩限幅/虚拟止挡/速度保护/STOP 全来自 `getup.hpp`）；离开 GETUP 恢复 dt=5 ms、PD 增益与 qfrc=0。**S8 核心未改**（`getup.hpp` SHA `2c1b443e…`，交付原件；无旧权重/ONNX；`s8_getup.py` ctypes + `s8_capi.cpp` + `build_s8.sh` 自动构建 `libs8.so`）。
> **实测（P3，`eval/s8_getup_new_fsm/`）**：
> - 隔离 bench（`s8_f160_bench.py`，F160 plant）：基线 S8 从 READY → HOLD2s **4.56 s**（z .436）；从 PASSIVE 趴地 → FOLD/RISE/HOLD **8.04 s**（z .412）；up_min 1.000。
> - FSM 内：READY→`u`：CAPTURE(0.02)→CONFIRM(0.82)→SOFTEN(1.38)→HOLD(2.58)→2 s→FACTORY_STAND（z .436；FS 1 s 后 z .455, up 1.000）；PASSIVE 2.2 s（z .209）→`u`：CAPTURE→FOLD(0.82 rel)→RISE(2.42)→CONFIRM(4.42)→SOFTEN(4.86)→HOLD(6.06)→FACTORY_STAND（z .412；FS 1 s 后 z .443, up .999）。`8` from PASSIVE 同样成功；`u` 中按 `0` → PASSIVE 且恢复 dt=5 ms / PD / qfrc=0（有测试）；CLI `PASSIVE:2.2,GETUP:10.0,FACTORY_STAND:1.0` 通过（z .4427, up .9993）。
> - **测试 82 OK / 0 FAIL**（+4 `test_s8_getup`：READY→u、PASSIVE→u、8/O from PASSIVE + 0 取消恢复、CLI smoke；static audit 仍通过——`_step_getup` 不读 root_xyz）。`u`/GETUP 仅 GETUP 状态有效；**S8 仍 SIM_ONLY，未放行真机**（1.8 kN 接触尖峰/14.30 rad/s 腿速/部分滚背/random 177/207 safe/nudge 8/12；STOP 后机械状态未验证）。P3 GUI 以 `--model ctrl_200 --lane lab` 重启（PID 929496，log `logs/gui_20261224_184414.csv`，0 error；banner `u=起身(S8)`）；旧 `as2w_fsm` 的 S8 起身保持（commit `ee2e6b1`）。
> **v9（2026-12-24 下午：W2.5 S1 `ctrl_200` 替换 C2_50 作为 FSM 里的 W2 试测权重）**：新增 `--model ctrl_200`（别名 `ctrl200`/`s1ctrl`/`s1ctrl_200`/`w2`/`w2ctrl`；**键盘 `b` 现在 = ctrl_200**；脚本 `CTRL_200WALK`；`--policy-ctrl200`）；**C2_50 保留 A/B**（`--model c2_50` / 键 **`m`** / `C2_50WALK`）；`soup75` 键 **`n`**。ctrl_200：ONNX SHA **`6526562a…2fa3`**（P3 s1ctrl_200；model.pt SHA `28eed976…9cd9`）；`models/w2_ctrl_200/{policy.onnx, model.pt, export.json, train_config.json, manifest.txt}`；证据 `eval/w2_ctrl_200/{summary.json, strict_flat.json, lane_summary.json, lane_eval.csv, gate_direct_g6.json, second_sim_quick.json, s1ctrl_200.json/.eval.log, ALL_STAGES_20_50_100_200_SUMMARY.md, JUDGMENT.md, verify_s1_pipeline.json, probe_ctrl_200.py/log}`。**同一 W2 合同**（342/16、6×57、无 memory、cmd×[2,2,.25]、leg .25、wheel 10、alpha 1.0、无 cap/soft、clip100、腿 55/2、轮 kd2、settle=0、heading hold/wz 优先）→ 复用 `W2Pilot`。**W2.5 S1：对照臂 stage-200（`s1ctrl_200`，base reward+PPO，无对称奖励处理）；S1 队列已完成但研究判负**：无阶段达抬幅差改善判据、无阶段通过研究筛选门 → `promotable=false`/`continue_training=false`；ctrl_200 是**对照臂**、不是候选，SIM_ONLY，不可上真机/部署。W2.5 评估：flat 直/倒/侧/转/零各 6/6（30/30）、strict flat **8/9（knee_x/左前膝未过）**、gait **11/15**（fail vx_pos/wz_neg_02/wz_pos/wz_neg）、lab 6/6 .45–1.2、long 5/6 .45 & 6/6 .6–1.2、wide/stones 6/6、flightB 2/6 .45 & 1/6 .6、flightC 1/6 .45 & 2/6 .6、stairs10/20 6/6、second-sim flat/vy/wz/rough/obst 2/2、stairs/down 0/2、rc_climb 4/4；200 的 108 次扩展楼梯回归 ctrl 98/108（C2_50 为 66/72；trt 90/108）——**gate 与 108 扩展必须并列看**。
> **FSM 实测（P3，`eval/w2_ctrl_200/probe_ctrl_200_fsm.log`）**：flat straight .3 → vx .32（dx +.94/3s）；满 W 1.2 → vx≈.61（dx +1.76；平地步态仍 ~.6 饱和）；reverse −.3 → dx −.75；strafe .3 → dy +.70；turn wz .4 → +.61 rad/2s；zero 保持 0；**lab 1.2 4.7 s → 8 FS 平台 (2.95,−2.96,1.00)；long 1.2 6.1 s → FS (−0.69,−4.98,1.78)；wide .6 9.0 s → FS；stones .6 6.5 s → FS 平台 (top .30)**；**flightB .6 8.0 s → FS 平台 (up_min .96，单次；W2.5 6 种子仅 1/6，非门通过)**；flightC .6 8 s 掉（W2.5 2/6）。测试 **88 OK / 0 FAIL**（+4 `test_ctrl_200_model`）。**v454 仍默认（平地不限速 1.0）**；P3 GUI 以 `./run.sh --model ctrl_200 --lane lab` 启动（PID 582595，READY，log `logs/gui_20261224_152751.csv`，0 error）；键 `b`=ctrl_200、`m`=c2_50、`n`=soup75、`2`=v454、`v`=F160、`z` 慢速；到顶松杆/8。
> **v8（2026-12-24：W2.4 C2_50 替换 soup75 作为 FSM 里的 W2 试测权重）**：新增 `--model c2_50`（别名 `c2`/`w2`/`w2c2`/`w2c2_50`；**键盘 `b` 现在 = c2_50**；脚本状态 `C2_50WALK`；`--w2-fwd-max` 默认 1.20；`z` 慢速×0.5→0.60；`--policy-c2`）。**`soup75` 保留作 A/B**：`--model soup75` / 键 **`n`** / 脚本 `SOUP75WALK`（SHA `90402542…`）。C2_50：ONNX SHA **`bac33a72…b3ae1`**（本地与 P3 一致）；`models/w2_c2_50/{policy.onnx, model.pt(af558b2c…), export.json, train_config.json, export.log}`；证据 `eval/w2_c2_50/{summary.json, strict_flat.json, lane_summary.json, lane_eval.csv, gate_direct_g6.json, second_sim_quick.json, matrix_c2_50.csv, gates_checked.json, probe_c2_50.py, probe_c2_50_fsm.log}`。**合同与 soup75 相同（W2 合同，独立 W2Pilot 分支）**：342 obs（6×57 最新在前、无 memory、18 通道 cmd-blind masked）；command obs ×**[2,2,0.25]**；leg **0.25**；wheel **10**；`leg_action_alpha=1.0`；无轮 cap、无 soft limits；clip ±100；last_action=上一拍裁剪后 action；腿 kp55/kd2、轮 kp0/kd2.0；settle=0；heading hold（显式 wz 优先）；50 Hz/5 ms。**W2.4 评估（`eval/w2_c2_50/`）**：flat 直/倒/侧/转/零各 6/6（30/30）；strict flat **8/9**（`knee_x`/左前膝未过）；gait **11/15**（失败 vx_pos、wz_neg_02、wz_pos、wz_neg）；lab **6/6** at .45/.6/1.0/1.2；long 6/6 at .6/1.0/1.2（.45 5/6）；wide 6/6；stones 6/6；stairs10/20 6/6 at .32；flightB 1–2/6、flightC 0–2/6；第二仿真器 flat/vy/wz/rough/obst 2/2、stairs_fwd/down 0/2、rc_climb 4/4；`gates_checked`: failed **[strict, gait, long, zero, cone]** → `promotable=false`。**SIM_ONLY 研究权重，未过左前膝/完整运动验收，不可上真机/部署。**
> **FSM 实测（P3，`eval/w2_c2_50/probe_c2_50_fsm.log`）**：flat straight .3 → vx .32（dx +0.95/3s）；**满 W 1.2 → vx≈.61（dx +1.77；平地步态 ~.6 饱和，比 v454 不限速 1.0 慢）**；reverse −.3 → dx −.75；strafe .3 → dy +.68；turn wz .4 → +0.63 rad/2s；zero 保持 0；**lab 1.2 drive 4.7 s → 8 FS 平台 (2.92,−3.00,1.00) up_min .91；long 1.2 6.1 s → FS 平台 (−0.66,−5.03,1.77)；wide .6 9.0 s → FS 平台；stones .6 6.5 s → FS 平台 (top 0.30)；flightB .6 8 s 掉；flightC .6 8 s 单次到 FS 平台 (up_min .89, 单试验/非验收——W2.4 6 种子 2/6)**。测试 **88 OK / 0 FAIL**（+4：C2_50 contract/strict flat 8/9、flat all-dir、stairs lab/long/wide/stones、CLI smoke）。**v454 仍是默认（平地不限速 1.0）；C2_50 仅 W2 试测；P3 GUI 以 `--model c2_50 --lane lab` 启动（PID 190530；READY；自动 log `logs/gui_20261224_101805.csv`；0 error）**；键：`b`↔c2_50、`n`↔soup75、`2`/□→v454、`v`/△→F160、`z` 慢速；到顶松杆/8。
> **v7（2026-12-23：W2.1 soup75 接入 FSM 试测）**：新增 `--model soup75`（别名 `w2`/`w2soup75`；键盘 **`b`** 切换；脚本状态 `SOUP75WALK`；`--w2-fwd-max` 默认 1.20；`z` 慢速×0.5→0.60）。**W2.1 soup75 = 全地形合一学生**（ONNX SHA **`90402542…d31c`**；模型/合同 `models/w2_soup75/`：`policy.onnx`、`export.json`、`train_config.json`、`model.pt`、`eval/w2_soup75/unified_contract_v1.json`、`REPORT_W2_1_STAGE.md`、`REPORT_W2_2_*`）。**W2 合同与 v454/F160 不同（独立分支，勿混）**：342 obs（6×57 最新在前、无 memory）；command obs ×**[2.0, 2.0, 0.25]**；leg target=default+**0.25**×a；wheel dq=**10**×a；`leg_action_alpha=1.0`（无 EMA）；**无轮 cap、无 soft limits**；raw clip ±100；last_action=上一拍裁剪后 student action；reset 首帧复制 6 帧；腿 **kp55/kd2**、轮 **kp0/kd2.0**；**settle=0**（W2.1 上梯协议）；heading hold `wz=clip(1*(yaw0−yaw),±0.6)` 仅在无显式 wz 时（平地转向 wz 输入优先）；满 W→vx 1.20、`z`→0.60。探针（`eval/w2_soup75/probe_soup75_fsm.log`）：平地 straight .3→vx .31（dx .91/3s）、**满 W 1.2→vx≈.61**（soup75 平地步态饱和 ~0.6 m/s，比 v454 不限速 1.0 慢）、reverse −.3→dx −.74、strafe .3→dy +.69、turn wz .4→+0.62 rad/2s、zero 保持 0；**lab 满 W 1.2 drive 4.7 s → FACTORY_STAND 平台 (2.92,−2.95,1.00) up_min .91；long .6 6.1 s → (−1.03,−4.94,1.81)；wide .6 9.0 s → 平台；flightB/C 8 s 仍掉（与 W2.1 一致，未解决）**。测试 **88 OK / 0 FAIL**（+4：contract、flat all-dir、stairs lab/long、CLI smoke soup75）。**W2.1 不是候选、SIM_ONLY；未授权真机/部署；未改任何硬件增益/合同；v454 仍为默认**；P3 GUI 以 `--model soup75 --lane lab` 启动（PID 3659463，log `logs/gui_20261223_143606.csv`）供手感测试；按 `2` 回 v454、`b` 切 soup75、`v` F160。W2.2 计划：见 `docs` 2026-12-23 节（B critic 收尾 → C 约束 PPO 20/50/100/200 → 数据/DAgger flightB/C → 统一验收）；**soup75 平地速度只有 ~0.6 m/s，平地不限速仍用 v454**。
> **v6（2026-12-22 下午：改成 `deploy_k1012_m120_20261222_DRY_RUN_ONLY.tar.gz` 的模型/合同）**：部署包 `tree/models/k1012_m120/policy.onnx`（SHA **f4e580e7…**）与之前的 `v454r2.onnx` **完全同字节**（`policy.onnx == 旧 v454r2.onnx`，SHA 相同）→ **运行时行为不变**：默认 `2`/□/`W` = k1012_m120（平地不限速 1.2→vx≈1.00；上梯用 `z` 慢速×0.5 或 L2 / `--slow` / `--fwd-max 0.8`）。本次把部署包资产/合同/证据纳入：`models/k1012_m120/` 现有 `policy.onnx`（deploy 主模型，canonical）、`native_policy.onnx`（源 native 1.07MB，改名避免与 deploy policy.onnx 混淆）、`deploy.yaml`、`parity_tape.csv`（378 行）、`tape_meta.json`、`README-K1012-M120-DEPLOY.md`、`provider_reference/`（provider manifest/README/SHA/verify/evidence/contract/export/identity/train_config）、以及 `eval/deploy_k1012_m120_20261222/`（`README_交接.md`、`MANIFEST.json`、`SHA256SUMS.txt`、`evidence/`、`kit_README.md`）。新增测试 `test_deploy_k1012_contract`：**deploy.yaml 与运行时逐项一致**（腿 55/2、轮 0/1 即 kd1 diagnostic、default_joint_pos、342/16/mem4、初始 memory 0、raw ratio .5/1/.5、leg .25/wheel 10、clip100、wheel_target_clip500、vx[-0.8,+1.2]/vy.4/wz.8、accel(4,3,6)/decel(5,3,6)、fall_gravity_z −0.53、**不按 router/memory 自动降速**）✔。**包状态如实**：`DRY_RUN_ONLY`（source SIM_ONLY；motion_gate=CLOSED / dry_run_only；hardware_enabled=false；hardware_runtime_certified=false；hardware_motion_clearance=NOT_CLEARED；`sim2sim.status=missing`；x86 offline only：CTest 2/2、HIP sign=1 AUDIT PASS、C++/oracle parity 378 帧×5 场景）→ **不是 READY、未做 CPRO 构建/dry-run/HDC/LowCmd/真机运动；未申请任何运动**。k1012_m120 的 deploy 合同轮 **kd1 diagnostic**（训练 kd2 未对齐）、源证据 满杆 1.2 完整 FSM 9/18 登顶/long 0/6（外部降 0.32 的 16/18 不作默认能力）——与本地诊断一致：默认 1.2 平地不限速、上梯需显式 z/L2/--slow/--fwd-max 0.8。测试 **88 OK / 0 FAIL**。
> **v5（2026-12-22 午：平地不限速）**：用户要求"平地策略不限速" → 默认 `--fwd-max 1.20`（= v449 原范围，满 W→vx 1.20→实际 ~1.00 m/s，3 s +2.82 m；v454 平地分支=v449 完全不变）。**上楼梯需慢速**（K1012 full W 1.2 上梯会倾停，实测）：**键盘按 `z` 切慢速 ×0.5（满 W→vx 0.60，再按 z 回全速）**；**手柄按住 `L2`（精细 ×0.4 → vx 0.48）**；或启动 `--slow` / `--fwd-max 0.8`（stair-safe preset，timings 4.1/7.0/5.3/2.3/2.7 s）；台阶上用 z/L2/--slow 后到顶松杆→8 站定（慢速 z → cmd .60，timings 4.3/7.6/5.4/2.65/3.3 s）。**默认 K1012 v454**（`2`/□/`W`；`models/k1012_m120/v454r2.onnx` f4e580e7…；up=K1012 native b8258567…；flat/down=v449；diagnostic wheel kd1；训练 kd2 → 非训练等价；SIM_ONLY/CLOSED/false/未放行；左前腿姿态带 9.5% 待复核）。旧 v454r2 = `--model v454_old`（慢速 z/L2 同样可用）；`v`/△ = v453 F160 直连（不受 z 影响）；`--model v449` legacy。
> 实测（P3，64 OK / 0 FAIL）：flat 满 W（默认 1.2）dx **+2.82/3 s**、vx_med **1.00**、cmd 1.20；慢速 z ON → cmd 0.60、dx +1.73/3 s；flat 与 v449 80 拍 parity 0；倒车/横移/转向/零杆保持不变；沙 full W 6 s → x +5.23；上梯（z 慢速）drive lab 4.3 / wide 7.6 / long 5.4 / flightB 2.65 / flightC 3.3 s → 松杆 → 8 全 FS 平台（up_min .93–.98）；上梯 cap：.80/.85 直线可上，.90 long、1.0 lab/wide/long、1.2 全倾停（见 `eval/probe_k1012_speed2.log`）；旧石阶 30 cm 仍不行（`--model v449`）。
> **v3（2026-12-21 晚，按 v454 重新部署）**：用户交付 `AS2W-v454-F160-Unified-SIM_ONLY-r2.zip` → 已并入 `models/v454_r2/`（`v454r2.onnx` SHA `259d841f…c9ee`；manifest: `changed_actions_per_256 flat=0 down=0 up=256`；同 v449 接口/外层路由/停车/切换保护；**上楼梯分支改为 F160 直连**，取消旧 vx 0.48 裁剪/镜像/转向注入/动作差动；wheel kd1 沿用，F160 训练 kd2/接触限位/jam_brake 未对齐，**SIM_ONLY / hardware_enabled=false / motion_gate=CLOSED**）。
> **现在默认模型 = v454**：`2`/`□` → **v454 合一模型**（`FLATWALK`；平地/转向/倒车/横移/零杆保持 = v449 不变；上楼梯 = F160 直连；342+mem4；wheel kd1；**满 W→vx 0.60**；零杆会停/保持）；`v`/`△` → **F160 直连模型**（v453；342/16；wheel kd2；满 W→vx 0.45；30 拍 settle；机头 yaw 航向保持；零杆不停）；老 v449 仅作 **CLI 对照 `--model v449`**（满 W 1.2 平地 + 旧石阶 30 cm；无按键）。
> v454 实测（P3，56 OK / 0 FAIL）：flat 与旧 v449 逐拍动作/qpos 完全一致（80 拍 max|d|=0）；flat 满 W→vx .61；零杆保持（2.5 s 滑 0.042 m）；沙/泥/倒车/横移/转向正常；**上 lab/wide/long/flightB/flightC**：满 W(0.6) → 松杆(零杆停车) → 按 8 → FACTORY_STAND 在平台（lab 4.3 s、wide 7.8 s、long 6.2 s、flightB 2.9 s、flightC 3.85 s）；旧石阶 30 cm 在 v454 下会倾停（F160 上楼梯分支 OOD）→ 需旧石阶用 `--model v449` 或纯 F160 也行不了。详见 §2b / §4。

> **v2（2026-12-21 晚，用户第二轮要求）**："F160 的合一模型不应该合入到平地斜坡+下楼梯和之前 v449 一样吗？地形和之前 fsm 保持一致"。
> 本目录 = **独立的新 FSM**：**机器人/物理 = F160 交付环境资产**；**地形 = 老 FSM 世界（原样）**；**按键切换两个合一模型**：
> **`2`/□ = v449 合一模型**（平地/转向/倒车/横移/斜坡/下楼梯(斜坡下行)/旧石阶/零杆保持，与老 FSM 同一策略与合同）；
> **`v` / 手柄 `△` = F160 合一模型**（上楼梯/直行；v453 F160）。**手柄不使用 R3**：`□`=v449、`△`=F160、`○`=站定、`×`=松杆、`Select`=被动、`Start`/`R`=重置、`L1`/`R1`/D-pad←→=上一/下一 lane。
> 不导入老 `as2w_fsm.py`；老 FSM 保留 legacy。**SIM_ONLY，未上真机/CPRO。**

## 1. 独立性 / 来源

- 入口：`unified_fsm.py`、`run.sh`；`README.md`；`tests/test_unified_fsm.py`（51 项）+ `tests/reference_f160_stair.py`（仅测试 parity 参考）；`eval/`。
- **环境 = F160 交付包**（`04-部署/交付包/AS2W-v453-F160-SIM_ONLY-r1`）：`env/robot.xml`（27.512 kg）、`env/meshes/`（18 STL）、`env/harness_mj.py` 原样（StrictRunner/ExpertPilot/`stair_r1_cmd1`）；`models/f160_v453/`（policy.onnx SHA `c7bb0577…ce22fb`、contract/export/golden/SHA）；`models/v449/`（`v449.onnx` SHA `1bda23a2…f8de`、deploy.yaml/flags/MANIFEST/README，来自老 `policies/v449*`）。
- **地形 = 老 FSM 世界原样**：`env/legacy/as2w_scene.xml`（从老 `flat/as2w_scene.xml` 拷贝）；`env/world.py` 把它与 F160 robot 合并生成 `env/world_f160.xml`：
  - 地形/材质/摩擦/灯光/相机**全部保留**：地面 `.62`、沙（1.1）泥（0.42）水、碎石 185、4 圆锥、5 障碍、旧石阶 10/20/30 cm+坡、lab 楼梯 17/15/15/13+平台 0.4+3 m 坡、flightB 6/12/18+gap+平台 0.8+坡、flightC 8/16/24+gap+平台 0.8+坡、wide 5×16 tread .70 宽 2.0、long 9×15、bounds。
  - 仅替换机器人（F160 `robot.xml`）、F160 物理（5 ms implicitfast/elliptic/impratio10）、F160 原生 affine PD / armature .01 / frictionloss .5/.15 / 圆柱+STL 轮，并加 harness `_patch_robot`（脚 μ1.0/solref .007 + `{leg}_foot_mesh_col`）。base/legs μ.35/solref .02。
  - 地形在静态子体（`lab_stairs`/`stair_flights`/`wide_stair`/`long_stair`/`cones`/`gravel`/`bounds`）→ 本 FSM 把 `sim.contact_scan()` 覆写为**轮 vs 所有非机器人地形**（world+静态体；排除 robot 自身）；这样 F160 摆腿软限位在旧世界台阶上才正确（老 FSM 曾只数 body 0 漏静态体 → trot 退化）。v449 不使用 loads。
- 运行时**不导入** `as2w_fsm`/`f160_stair`/老 `gamepad.py`；手柄读取是本目录自带的 `unified_fsm/gamepad.py`（从老 Gamepad 拆出并**改了映射：不含 R3/L3 绑定**）；`--list-lanes`/lane 表只在显式重置用。

## 2. 合一模型（v454 默认 + F160 直连；走行中可 `2`↔`v` 直接换，不瞬移）

### 2b. v454 合一模型（默认 = K1012 m120 诊断版，2026-12-22）

- 资产：`models/k1012_m120/v454r2.onnx`（SHA **`f4e580e7f91d2120b90413b4ac7c8f99e819cfb02bb372f9482e44a72c8571c2`**；`manifest.json`: policy_id=wrap_F120_k500, parent=v449 `1bda23a2…`, up=K1012 native `b8258567…`, `changed_actions_per_256={flat:0,down:0,up:256}`, `unchanged_outside_up=true`, `motion_gate=CLOSED`, `hardware_enabled=false`）；`policy.onnx`=K1012 m120 native `b8258567…`；`build.py/export.json/identity.json/train_config.json/README.md` 原样（来自 `02-训练/权重/K1012_m120_SIM_ONLY`）。
- 行为：同 v449 接口/外层路由/停车/切换保护；**平地/转向/倒车/横移/下坡 = v449 不变**（80 拍 flat 对拍 action/qpos 0 差）；**上楼梯分支 = K1012 m120 native**（替代旧 v453 F160）。`V449Pilot` 包装：342 obs + memory 4；raw graph；腿 kp55/kd2、**轮 kd1（diagnostic）**；heading assist 默认关；零杆由图内停车网络保持/刹停；**满 W→vx 1.20（默认，平地不限速；= v449 原范围 → 实测 vx≈1.00 m/s）**；`--fwd-max` 可设全局上限（如 0.8）、`--slow`/`z`（×0.5 → vx .60）、手柄 L2（×0.4 → .48）用于上梯；反向/横移/转向不裁；旧 `v454_old` 同样默认 1.20 + z/L2 慢速。
- **平地不限速（用户 2026-12-22 要求）**：v454 平地分支=v449（旧 v449 满 W 1.2→vx≈1.0 m/s）；之前为旧 F160 上梯分支把全 W 压到 0.60/0.80 → 平地只有 .61/.76 m/s。现默认 `FWD_MAX=1.20` → **平地满 W cmd 1.20、vx≈1.00 m/s（3 s +2.82 m，与旧 v449 一致）**；half W（stick .6→cmd .6）→ vx≈0.61。`--fwd-max` 仍可限速（0.8 = stair-safe preset，flat vx≈.76；0.6 = 旧默认 vx≈.61）。
- **上梯慢速（显式操作，无自动场景门控）**：K1012 上梯分支持训 vx .30–.45；本环境实测 .80/.85 直线可上、≥.90 部分/全倾停、1.2 全倾停。**键盘 `z` 切换慢速 ×0.5**（满 W→vx 0.60；`[slow] ON/OFF` 打印；再按 z 回全速；`--slow` 启动即慢速；只作用于 v454/v454_old/v449，F160 直连不受影响）；**手柄按住 `L2`**（`gamepad.command()` 精细 ×0.4 → vx 0.48）；或 `--fwd-max 0.8`（stair timing 4.1/7.0/5.3/2.3/2.7 s；z 慢速 timing 4.3/7.6/5.4/2.65/3.3 s）。默认全 W 上梯会倾停 → 上梯前请 z / L2 / --slow / --fwd-max 0.8。`telemetry` 增 `slow`。
- 实测（P3 老地形 + F160-native 植物，**88 OK / 0 FAIL**，默认平地不限速 1.20）：flat 满 W dx **+2.82/3 s**（vx 1.00, cmd 1.20）；half W（.6→cmd .60）dx +1.73；**z 慢速**：cmd 0.60、dx +1.73/3 s（全速 +2.82）；零杆保持 2.5 s 滑 .042 m；倒车 −1.01、横移 +0.82、转向 +1.39 rad；沙 full W 6 s → x +5.23（up_min .97）；泥反向 −1.73；**上梯（z 慢速，满 W×0.5→cmd 0.60）→ 松杆(零杆停) → 8 站定**：lab 4.3 s → (2.46,−3.17,1.05)；wide 7.6 → (5.77,−10.40,1.25)；long 5.4 → (−1.33,−5.15,1.81)；flightB 2.65 → (−8.68,−2.05,.60)；flightC 3.3 → (−8.65,−6.32,.63)，全部 FS 平台、up_min .93–.98。`--fwd-max 0.8` 等价 stair-safe：drive lab 4.1 / wide 7.0 / long 5.3 / flightB 2.3 / flightC 2.7 s 全 FS 平台（vx .76）。上梯 cap 扫：.80/.85 五梯可上；.90 long 倾停；1.0 lab/wide/long 倾停；1.2 五梯全倾停（`eval/probe_k1012_speed2.log`）；旧石阶 30 cm 仍不行；不自动停顶。
- **fallback**：`--model v454_old` = 旧 v454r2（`models/v454_r2/v454r2.onnx` SHA `259d841f…`；up=v453 F160；kd1；默认同样平地 1.20 + z/L2 慢速）；实测 `--slow` lab 4.7 s → FS 平台。`--model f160` = v453 F160 直连（`v`/△；不变）。`--model v449` legacy（旧石阶/满 W 1.2）。
- 交付包原件（未改）：`X:/Items/as2w-ultra/02-训练/权重/K1012_m120_SIM_ONLY/`（含 `diagnostic_only/v454r2.onnx`、`native/policy.onnx`、`native/model_120.pt`、eval、training 等 56 文件 SHA 校验）。

## 3. Lanes（老世界坐标；`--list-lanes`）

| 键 | lane | 起点 (x,y) | yaw | 说明 |
|---|---|---|---|---|
| 1 | `spawn` | (0.00, 0.00) | 0 | 老出生点（沙/泥之间平地）；默认；前方沙→平地，后方泥 |
| 3 | `flat` | (4.80, −8.00) | 0 | 老翻转空地，前 ~4 m 平地（v449 平地/转向/倒车测试） |
| 4 | `lab` | (−0.30, −3.00) | 0 | 老 lab 楼梯（17/15/15/13、宽1.2、平台0.4、3 m 坡） |
| 5 | `wide` | (1.50, −10.20) | 0 | 宽踏面 5×16、tread .70、宽2.0、平台0.8、坡 |
| 6 | `long` | (−5.20, −5.20) | 0 | 长楼梯 9×15、tread .30、宽1.6、平台0.8、坡 |
| 7 | `flightB` | (−10.20, −2.00) | 0 | 6/12/18 + gap 0.15 + 平台 0.8 + 坡（**起点 −10.20** 为 F160 实测可用；−10.35 会掉） |
| 9 | `flightC` | (−10.35, −6.20) | 0 | 8/16/24 + gap 0.15 + 平台 0.8 + 坡（24 cm OOD） |
| g | `stones` | (−4.20, 0.00) | **+90°** | 旧石阶 10/20/30 cm，朝 +y，后接坡（v449 可上；F160 不行） |

重建世界：`python env/world.py`（stdlib；`env/robot.xml` + `env/legacy/as2w_scene.xml` → `env/world_f160.xml`）。

## 4. 实测（P3；`tests/test_unified_fsm.py` **88 OK / 0 FAIL**；日志 `eval/test_unified_fsm.log`）

- **env/contract 审计**：27.512 kg；5 ms implicitfast/elliptic/impratio10；armature .01/frictionloss .5/.15；圆柱+STL 轮；老地形 bodies 7 个（lab_stairs/stair_flights/wide_stair/long_stair/cones/gravel/bounds）、ground μ.62、sand 1.1、mud .42、step μ1.0/solref .007 原样；robot base/legs .35/.02、foot 1.0/.007；v449 档腿 55/2、轮 kd1 ±15/±12；F160 档腿 55/2、轮 kd2；F160 行走中轮载 ~277 N。
- **F160 contract parity**：ExpertPilot vs golden 已验证参考 80 拍 a/q_target/wheel 最大差 **0.0**。
- READY 冻结 2 s drift 0；FACTORY_STAND 2 s up_min .999。
- **F160 键 v + 满 W(0.45) → 按 8**（含 0.6 s settle；老地形，F160 plant）：
  lab yaw0 drive 4.7 → (2.51,−2.94,1.05) up_min .89；lab +10 5.7 → (2.55,−2.60,1.04) up_min .86；lab −10 4.8 → (2.54,−3.23,1.04) up_min .90；
  wide 9.0 → (5.77,−9.98,1.26) up_min .90；wide +10 9.0 → (5.94,−9.67,1.26)；
  long 6.1 → (−1.26,−4.97,1.81) up_min .90；**flightB（起点 −10.20）5.9 → (−8.64,−1.87,0.59) up_min .92**（drive 5.7–6.2 均可达；6.2 后开始掉）；**flightC 8.2 → (−7.93,−5.64,0.78) up_min .90**（x0 −10.35 drive 7.6–8.4 可用；≥8.8 掉）；全部 FS 站定（up_end .96–1.00）。
  F160 平地：W 2.5 s +1.25 m；零杆 2.5 s +1.13 m（不停）；反向 +0.89 m（钳 0 不倒）；wz/vy 无效；space 后 +0.49 m/s；旧石阶失败（30 cm；由 v449 负责）。
  **按 8 时机**（READY、满 W、含 settle）：lab 4.5–5.1 s（+10 5.4–6.0；−10 4.6–5.2）；wide 8.6–9.4；long 5.9–6.5；flightB 5.7–6.2；flightC 7.6–8.4。太早踩边、太晚走平台后坡/掉；无自动停顶。
- **v449 键 2（老地形，F160 plant）**：flat 0.6→dx +1.73 (vx .61)、1.2→+2.82；**零杆保持/刹停**：0.8 走 1.5 s 后松杆 2.5 s 只再滑 **0.128 m**；反向 −0.4→dx −1.01；横移 +0.3→dy +0.82；转向 +0.5→dyaw +1.39 rad；spawn 过沙 +3.28 m；反向入泥 −1.58 m（泥上变慢，up=1.0）；
  **旧石阶**（lane stones +90°）W1.2 8 s → end y +4.73 z .53，up_min .98；**lab** W1.2 12 s → 上梯+下 3 m 坡到地面 x 7.70 z .46 up_min .87；**wide** 13 s → x 9.72 z .48 up_min .95；**long** 11 s → x 3.56 z .42 up_min .92；**flightC** 速度 1.0（12 s）→ x −1.92 z .45 up_min .98（**1.2 会卡在顶/掉**）；**flightB** 速度 0.7（10 s）→ x −5.46 z .47 up_min .97（**1.0/1.2 会掉**；0.6–0.8 可）。
- **切换**：flat 上 v449(W)→按 v→F160 行走中切（up=1.0）；F160 到 lab 顶→按 2 在走行中切 v449（零杆）→平台保持 moved 0.17 m、up_min .89、up_end 1.00；READY→2/v 直选；STAND 下 2/v 不启动；tilt 75°→PASSIVE→R→READY。
- 静态审计：无场景/自动标识符、无旧 import、`step()` 无世界坐标/lane 表/TOPS 读取、`root_xyz` 仅在 telemetry/main、TOPS 仅 lane_top/main。
- CLI：`--headless --lane flat --model v449 --script "FLATWALK:3.0,FACTORY_STAND:1.5" --cmd 0.8,0,0` → FS (6.97,−7.97,.46) up_min 1.0；`--lane lab --model f160 --script "F160WALK:4.7,FACTORY_STAND:2.6" --cmd 1.2,0,0` → FS (2.51,−2.94,1.04) up_min 1.0。


## 4e. 新 FSM 视频（关节力矩大小颜色显示）

- ideos/new_unified_v454_k1012_torque.mp4（10.7 s, 50 fps, 1280×720, 7.2 MB；脚本 	ools/make_torque_video.py）：**新的 unified_fsm**（v454 = K1012 m120 deploy policy.onnx f4e580e7…，平地不限速 1.2；上梯 z 慢速×0.5）实拍视频：
  ① 平地满 W 前进（cmd 1.20→vx≈1.00 m/s）→ ② W+右转 → ③ 松杆零杆停车 → ④ 上 lab 楼梯（z 慢速→cmd 0.60）→ 到顶松杆 → 8 站定。
  画面叠加：**各关节圆点 + 腿骨连线按 |τ|/limit 着色（绿低→黄→红高；limit：hip/thigh 60、calf 90、wheel 15 N·m）**；左下 16 关节实时力矩表（N·m，数值+色块）；右上色标；顶部 state/cmd/slow/t 与分段说明。力矩取 data.actuator_force。max|τ|=76.1 N·m；535 帧/50 fps。
  ideos/new_unified_v454_k1012_torque_poster.png（爬梯帧海报）、..._contact.png（4 帧联系表）。P3 同文件在 /home/robot/unified_fsm/videos/。
- GIF 版：ideos/new_unified_v454_k1012_torque.gif（全片 800×450，20 fps，214 帧，12.6 MB）；ideos/new_unified_v454_k1012_torque_stairs.gif（lab 上梯段 t=3.6–10.7 s，960×540，25 fps，178 帧，14.0 MB）。均由同一 MP4 经 ffmpeg 两遍调色板生成（imageio_ffmpeg 自带 ffmpeg）；P3 同文件在 /home/robot/unified_fsm/videos/。
- 旧的 Y23 老 FSM 后空翻/侧空翻视频仍在 ../as2w_fsm/videos/backflip.mp4、sideflip.mp4（老 FSM 技能；新 unified_fsm 不含空翻/侧空翻）。

## 4d. 日志（GUI，每拍「手柄数据 + 仿真数据」CSV）

- GUI 默认自动落盘：`unified_fsm/logs/gui_YYYYmmdd_HHMMSS.csv`（启动打印 `[log] 每拍手柄+仿真 CSV -> ...`；`--log-csv PATH` 指定路径、`--no-log` 关闭；`logs/test_pad_session.csv` 为虚拟手柄回归样本）。
- **每 20 ms 一行（50 Hz）**，37 列：
  - 时间/节拍：`wall_time, sim_t, dt_loop`；
  - 状态机：`state, prev_state, model, lane, router_up`（v454/v449 图内上梯路由 memory[0]）、`settle_left`（F160 直连 settle 剩余拍）；
  - 仿真数据：`x, y, z, yaw, upright, tilt, vx, vy`；
  - 策略指令：`cmd_vx, cmd_vy, cmd_wz`（该拍真正送进策略的指令，已含 v454 满W→0.6 / F160→0.45 映射、settle、航向保持）；
  - 输入：`stick_vx, stick_vy, stick_wz`（按键/手柄整形后 stick）、`src`（`pad`/`stick`/空）、`pad_connected`；
  - **手柄数据**：`pad_vx, pad_vy, pad_wz`（`gamepad.command()` 解析后的 vx/vy/wz；无输入时空）、`ax_lx, ax_ly, ax_rx, ax_l2`（原始 evdev 轴值 0–255）、`pad_actions`（该拍收到的按键动作，如 `triangle;circle;reset`；含义见 §4b / `gamepad.py`）；
  - 相机：`view_mode, cam_az, cam_el, cam_dist`。
- 手柄按键事件（`[pad] square -> v454` 等）仍在 `gui.log`（stderr/stdout）；CSV 是逐拍数据。**仅 GUI**（headless/script 不落盘；脚本/测试用 `[smoke]` telemetry）。
- 实测（P3 虚拟手柄 `eval/p3_gui_pad_sim_session_sample.csv`）：**1320 行 / 37 列**；`pad_connected=1` 825 行；`pad_vx` 最大 1.2；动作 `triangle→f160, circle→stand, start→reset, square→v454, ps→camera, cross→stop, circle→stand`；状态 `(v454,FLATWALK)/(v454,FACTORY_STAND)/(v454,READY)/(f160,F160WALK)/(f160,FACTORY_STAND)/(f160,READY)`；x 0→1.79 m；0 error。`eval/test_unified_fsm.py` 增 `test_logging`（telemetry `cmd` 值 v454 0.60 / F160 settle 0→0.45；TickLogger CSV 表头/行）→ **59 OK / 0 FAIL**。
- **关闭 MuJoCo 窗口后，终端显示仿真 log 的完整保存地址（默认 `--console-log path`）**：窗口关闭（X 按钮 / Alt-F4 / Ctrl+C 都会走 `finally`）→ 终端打印：
  ```
  [log] wrote N rows -> /home/robot/unified_fsm/logs/gui_YYYYmmdd_HHMMSS.csv
  [log] ===== 仿真 LOG 保存地址（完整路径）=====
  [log] 逐拍 CSV（全量，N 行 x 37 列，<bytes> bytes）: /home/robot/unified_fsm/logs/gui_YYYYmmdd_HHMMSS.csv
  [log] 摘要: rows=N wall=... sim_t=... state_counts={...} pad_ticks=... pad_actions=[...] end=(x,y,z) up=... model=... lane=...
  [log] 终端/事件 log 保存地址: /home/robot/unified_fsm/gui.log        （若 stdout 重定向到文件；终端直跑则是“控制台滚动输出”）
  [log] ===========================================
  ```
  → **完整绝对路径**（`--log-csv` 相对路径也 resolve 成绝对路径）+ 行数/列数/字节数 + 摘要 + 事件/终端 log 地址。**全量逐拍 CSV（50 Hz × 37 列，不抽样/不截断）** 就是该地址文件。
  `--console-log path`（默认，地址+摘要）/ `full`（地址+摘要+**再把全部 N 行 × 37 列原样打印到终端**）/ `summary`（仅一行摘要）/ `none`（关闭）；`--no-log` 关闭 CSV 与地址输出；`--log-csv PATH` 指定文件（打印时仍是绝对路径）。
  实测（P3，WM_DELETE 真实关窗）：默认 path 模式 856 行 session → 终端输出上述地址块（`逐拍 CSV（全量，856 行 x 37 列，132292 bytes）: /home/robot/unified_fsm/logs/test_close_path.csv` + `终端/事件 log 保存地址: /tmp/gui_close_path.log`）、无全文 dump、0 error（`eval/p3_gui_close_path_log_sample.log/.csv`）；`--console-log full` 模式另测 909 行 → summary + `FULL SIM LOG BEGIN` + header+909 行 + `END`，与 CSV 逐行一致（`eval/p3_gui_close_full_log_sample.log/.csv`）。
- 注意：**逐拍 CSV 是 2026-12-21 22:00 之后才加的**；更早的手柄操作只在 `gui.log` 里有事件级记录（`[model] -> ... (stick W)` / `PASSIVE (upright<0.53 guard)` / `[lane]` 等），没有逐拍手柄/仿真数据。用户 21:55 的 3 次尝试事件日志存为 `eval/p3_gui_user_pad_attempts_2155.log`。
- **用户真实手柄 session（22:00:28–22:03:15，8247 行）**：`eval/p3_gui_user_gamepad_session_2200.csv`；只动摇杆（无按键），实际爬上 **lab / long / wide**；两次 PASSIVE 都是开进地形：① long 楼梯下段近 −y 侧边 + 满舵/左横移 → 侧翻（`router_up=0`）；② 平地 (10.0,−6.7) 满 W 直行撞 y=−7.2 旧低障碍排 `obs3`（`router_up=1` → F160 直连，vx .60 超出 0.30–0.45 训练域）→ 骑上后翻倒。`router_up` 也会在平地/坡面触发（1787 拍中多次）。完整分析：`../docs/gamepad-session-20261221-2200-analysis.md`；建议：楼梯上正向直行、避免台阶边沿满舵+横移；避开 y=−7.2 障碍排（x≈9.0/9.6/10.2）；可 L2 精细或 `--fwd-max 0.45`。

## 4c. 视角（GUI）：默认跟随狗头；`c`/`C` 或手柄 `PS` 切换

- **chase（默认）**：镜头在狗后、方位角 = 狗头机身 yaw（`azimuth = degrees(yaw_s)`，MuJoCo free 相机里 az=0 即 −x 看向 +x = yaw0 的狗后），`lookat = base + 前向×0.75 + (0,0,0.42)`，`distance 3.2 m`，`elevation −27°`；机身 yaw 平滑跟随（圆上最短角，τ=0.09 s，跨 ±π 不绕远）。实测投影：机身基准点屏幕 **(51%, 80%)**、轮 **(51%, 95%)**、头顶 **(51%, 70%)** → 狗头始终在画面**底部中央**、前方视野朝狗头朝向；P3 实际 GUI 截图 `eval/view_chase_spawn.png` / `view_chase_flat.png`（+ 离屏 `view_chase_lab_render.png`）；XTest 实按 `3` + 长按 `W+Q` 转弯后 `view_chase_flat_after_turn.png`：狗头仍底部中央、世界随转向旋转（镜头跟着狗头转）。
- **free**：原 overview 自由视角（鼠标拖拽/滚轮环绕；lookat 仍跟狗头）；从 chase 切到 free 时保留当前相机姿态，随后由鼠标控制；再按 `c`/PS 切回 chase（平滑重新对准狗头 yaw）。
- 切换键：键盘 `c` / `C`、手柄 `PS`/Guide（`gamepad.py` 中 `ps → camera`；`×` 仍松杆）；`--view chase|free` 设初始（默认 chase）。**仅 GUI**；headless/script 不建相机。测试 `test_camera`：az=狗头 yaw、lookat 前向/上偏置、平滑速率、收敛、±π 跨绕（57 OK/0 FAIL）。另修复：GLFW 窗口给的大写 `W/A/S/D/Q/E/G` 键现在按小写处理（此前 GUI 窗口里按这些键不生效，只能终端/手柄）。
- 仅影响显示：相机不参与控制/状态机（`step()` 仍只读按键/摇杆/upright/时间/obs；chase 只读 `root_xyz`/`yaw` 供显示）。

## 4b. 手柄映射（不使用 R3！）

`unified_fsm/gamepad.py`（Linux evdev 纯 Python，自动识别 DualSense/通用手柄；无 python-evdev 依赖）。**不绑定 R3/L3**，没有 R3 的手柄也能切 F160：

| 手柄键（PS / Xbox 等价 evdev 码） | 动作 |
|---|---|
| `□` square / X (0x134) | **v454 合一模型（默认）**：READY 开始 / F160WALK 中切回 v454 / FLATWALK 无操作 |
| `△` triangle / Y (0x133) | **F160 合一模型**：READY 开始 / FLATWALK 中切入 / F160WALK 中再按 → FACTORY_STAND（同键盘 `v`） |
| `○` circle / B (0x131) | FACTORY_STAND（站定） |
| `×` cross / A (0x130) | 松杆 stick=0（v454/v449 保持/刹停；F160 直连零杆仍前移 —— 停车请按 ○/Select） |
| `Select` (0x13a) | PASSIVE |
| `Start` (0x13b) | 重置当前 lane → READY（=R） |
| `PS` / Guide (0x13c) | **切换视角** chase ↔ free（=键盘 `c`） |
| `L1` / `R1` (0x136/0x137) | 上一 / 下一 lane（重置到该 lane 起点 → READY） |
| D-pad ← / → / ↑ / ↓ | 上一 lane / 下一 lane / **切换 W3 权重（w3L_2000 ↔ w3L_3500）** / spawn lane（重置用 Start / R） |
| 左摇杆 X/Y、右摇杆 X、L2 | vx/vy（满 +1.2/−0.8、±0.4）、wz（±0.8）、精细 ×0.4（F160 只取 vx≥0→×0.45，vy/wz 不送） |
| `R3` / `L3` / `R2` | **不使用**（无绑定；原始事件被忽略） |

实测（P3 DualSense）：`[pad] connected: Sony Interactive Entertainment DualSense Wireless Controller @ /dev/input/event19`；`--no-gamepad` 纯键盘；headless/script 不启用手柄。测试：`test_gamepad`（映射无 R3、△=F160、□=v449、轴/精细、pad 动作序列全过）。

## 5. 限制 / 未做（如实）

- **v454 是默认合一模型**：平地/转向/倒车/横移/零杆保持/下坡 = v449 不变；上楼梯 = F160 直连；**旧石阶 30 cm 在 v454 下会倾停**（要旧石阶用 `--model v449` legacy，或接受此边界）；满 W→vx 0.60（平地上限 0.6 m/s，比旧 v449 1.2 慢；`--fwd-max 1.2` 可恢复平地全速但上窄梯有风险）；F160 训练 kd2/接触限位/jam_brake 未对齐（包注明 `training_equivalent=false`）；无自动停顶。
- **F160 直连（v/△）**：只上楼梯/前向；零杆前移；不能倒车/转向/横移；旧石阶(30 cm)不行；flightB 仅从起点 −10.20；按 8 时机敏感；无自动停顶。平地主用 v454；F160 直连作对照/备选。
- **旧 v449（`--model v449`，CLI only）**：满 W 1.2 平地、旧石阶 30 cm 仍可用（实测 flat +2.82 m、stones y+5.03）；无按键。
- **v449 在 F160 plant/老地形**：flat/steer/reverse/strafe/zero-hold/沙/泥/旧石阶/lab/wide/long/flightC(≤1.1)/flightB(0.6–0.8) 实测可用；但 **v449 满 W=1.2 时 flightB/flightC 会掉**（需降速 0.7 / 1.0）；**从顶平台面朝下走 steep 台阶（wide/long）会摔**（v449 下台阶不稳；下斜坡/下坡道 OK）——老 FSM 也未保证正下台阶；`--v449-heading-assist` 默认关（老 FSM 同）。
- 走行中切换模型不瞬移腿/位姿；F160↔v449 直接换（同一 robot/plant）；切换瞬间可能短暂晃（实测 up_min .86–1.0）。
- 无 GETUP（PASSIVE 后 R/lane 重置）；**STAND 后必须先 R/lane 回 READY 才能再走**（F160 起始姿态敏感；READY 冻结 reset 姿态；`reset_lane` 清 MjData ctrl/qacc_warmstart/qfrc/time 并 refwd 后清零 warmstart → 全新/复用 FSM 行为一致、可复现）。
- **手柄**：`unified_fsm/gamepad.py`（evdev 自动识别 DualSense/通用；**不含 R3/L3 绑定**）：`□`(X)=v449、`△`(Y)=F160（F160WALK 中再按=站定）、`○`(B)=站定、`×`(A)=松杆（不是 F160 刹车）、`Select`=PASSIVE、`Start`=重置当前 lane、`L1/R1`=上一/下一 lane、D-pad ←/→=lane、↑=重置、↓=spawn、左摇杆 vx/vy、右摇杆 wz、`L2`=精细 ×0.4；`R3/L3/R2` **不使用**（没有 R3 的手柄可用 △ 切 F160）。`--no-gamepad`（纯键盘）/`--gamepad-dev PATH`/`--gamepad-debug`；手柄仅在 GUI 模式启用（headless/script 不读手柄）。
- 无 CSV 日志、无空翻/特技/Stunt/AnyMotion（老 FSM 的那些技能不在新 FSM）；世界=老地形+新 F160 robot；相机自由视角（保留老 overview 相机）。
- **SIM_ONLY；未上真机、未改 CPRO、未改老 FSM（legacy）**；F160 `hardware_enabled=false`。

## 6. 运行 / 复跑（P3：`/home/robot/unified_fsm`）

```bash
cd /home/robot/unified_fsm
./run.sh                                   # GUI（默认 lane spawn, model v449, READY）
./run.sh --model v454 --lane lab            # 默认 K1012 m120 v454；旧 v454 用 --model v454_old；F160 直连用 --model f160
./run.sh --list-lanes
./run.sh --log-csv logs/my_session.csv      # 指定逐拍 CSV；默认自动 logs/gui_<时间>.csv；--no-log 关闭
./run.sh --console-log path                 # 默认：关窗后终端显示仿真 log 完整保存地址+摘要
./run.sh --console-log full                 # 关窗后地址+摘要+全部行×37列原样打印
./run.sh --console-log summary              # 只打一行摘要（none=不打印）
./run.sh --headless --lane flat --model v454 --script "FLATWALK:3.0,FACTORY_STAND:1.5" --cmd 1.2,0,0
./run.sh --headless --lane flat --model v454 --fwd-max 0.8 --script "FLATWALK:3.0,FACTORY_STAND:1.5" --cmd 1.2,0,0   # 0.8 上限（stair-safe）
./run.sh --headless --lane lab --model v454 --slow --script "FLATWALK:4.3,FACTORY_STAND:1.8" --cmd 1.2,0,0   # 上梯慢速（z/--slow）
./run.sh --headless --lane lab --model v454 --fwd-max 0.8 --script "FLATWALK:4.1,FACTORY_STAND:1.8" --cmd 1.2,0,0   # 或 0.8 上限
./run.sh --headless --lane lab --model f160 --script "F160WALK:4.7,FACTORY_STAND:2.6" --cmd 1.2,0,0
./run.sh --headless --lane flightB --model f160 --script "F160WALK:5.9,FACTORY_STAND:2.6" --cmd 1.2,0,0
python tests/test_unified_fsm.py           # 88 OK / 0 FAIL
python env/world.py                        # 重建 world_f160.xml（老地形 + F160 robot）
```
GUI 典型流程：**v454（默认 K1012，平地不限速）**：`3`(flat) → `W`/`2` → WASD/QE 走/转/倒/横（满 W→vx 1.20→~1.0 m/s）→ `space` 松杆停/保持或 `8` 站定。**v454 上楼**：`4`(lab)（或 5 wide / 6 long / 7 flightB / 9 flightC）→ **按 `z` 慢速（×0.5 → 满 W vx .60）** → 按住 W → 到顶松杆 → `8` 站定 → 再按 `z` 回全速；drive（z 慢速）lab **4.3 s** / wide **7.6** / long **5.4** / flightB **2.65** / flightC **3.3**。或手柄按住 **L2**（×0.4→vx .48）/ `--fwd-max 0.8`（timings 4.1/7.0/5.3/2.3/2.7）。默认全 W 上梯会倾停 → 上梯务必慢速；到顶/平台附近松杆，太晚走坡/掉。**F160 直连**：`v`/`△` 或 `--model f160`，到顶按 8（零杆不停）。**切换**：走行中 `2`↔`v`；`space`/`×` 松杆（v454 停/保持，F160 不停）；`0` 被动；`R` 重置当前 lane。
CLI 额外：`--model {v454,v454_old,f160,v449}`（默认 v454=K1012）、`--yaw`、`--fwd-max 1.20`（默认平地不限速；0.8 = stair-safe preset）、`--slow`（=z：×0.5 → 满 W vx .60，上梯用）、`--f160-fwd-max 0.45`、`--no-heading`、`--v449-heading-assist`、`--stand-kp/kd`、`--policy-v454/--policy-f160/--policy-v449`、`--world`、`--seconds`。

## 7. 关联文档

- 根因/诊断（老 FSM 里 F160 效果差）：`../docs/f160-fsm-gap-analysis-20261221.md`；第一阶段（只有 F160、简世界）`../docs/unified-fsm-f160-native-20261221.md`（含 v2 更新）。
- 老 FSM（legacy）：`../as2w_fsm.py`、`../README.md`、`../docs/unified-models-key-switch-20261221.md`。
- 不限速/慢速证据：`eval/test_unified_fsm.log`（flat full W +2.82/1.00、slow z cmd .60）、`eval/p3_cli_smoke.log`（flat 默认 1.2；lab --slow/--fwd-max .8；flightC --slow；F160；v454_old --slow）、`eval/probe_k1012_speed2.log`（上梯 cap 扫描）。
- K1012 证据：`eval/probe_k1012.log`（速度扫 .3–1.2 五梯，cap .60）、`eval/probe_k1012_speed2.log`（flat cmd→vx 表 + .80–1.10 上梯）、`eval/probe_k1012_080.log`（cap .80 top/stop/FS 窗口）、`eval/probe_k1012_adaptive.log`（router memory 自适应失败记录）、`eval/probe_k1012_fsm.log`（drive→松杆→8 站定，cap .60）、`eval/p3_cli_smoke.log`、`eval/test_unified_fsm.log`；`models/k1012_m120/` 原样资产。
- 证据：`eval/`（`test_unified_fsm.log`、`p3_*`、`probe_oldterrain_*.log`、`probe_flightC_newbase.log`、原型/诊断脚本）。

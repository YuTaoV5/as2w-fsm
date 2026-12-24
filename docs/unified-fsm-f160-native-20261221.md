# 新独立 FSM `unified_fsm/` v2：F160 原生环境 + 老 FSM 地形 + 双合一模型（2026-12-21 晚，SIM_ONLY）

> 用户第二轮："F160 的合一模型不应该合入到平地斜坡+下楼梯和之前 v449 一样吗？地形和之前 fsm 保持一致"。
> 结论：v2 把 **地形换回老 FSM 世界原样**（沙/泥/水/碎石/圆锥/障碍/旧石阶/全部楼梯+平台+斜坡），并在 F160-native 环境上**同时接入两个按键可切的合一模型**：
> **`2`/□ = v449 合一模型**（平地/转向/倒车/横移/斜坡/下坡/旧石阶/零杆保持 —— 与老 FSM 同一策略/合同）；
> **`v` / 手柄 `△` = F160 合一模型**（上楼梯/直行 —— v453 F160）。**手柄不使用 R3**：`□`=v449、`△`=F160、`○`=站定、`×`=松杆、`Select`=被动、`Start`/`R`=重置、`L1/R1`/D-pad←→=上一/下一 lane；R3/L3/R2 无绑定。
> 详细说明见 [`../unified_fsm/README.md`](../unified_fsm/README.md)；实测 `tests/test_unified_fsm.py` **55 OK / 0 FAIL**（含手柄映射/pad 动作测试；无 R3）。

## 相对 v1 的变化
- 地形：v1 是自建 8 条简化 lane（仅台阶/平台/斜坡）→ v2 = **老 `flat/as2w_scene.xml` 地形原样**并入 F160 robot/物理（`env/world.py` 合并生成 `env/world_f160.xml`；`env/legacy/as2w_scene.xml` 拷贝）。
- 模型：v1 只有 F160 → v2 **v449 + F160 双合一模型，按键切换**（走行中 `2`↔`v` 直接切；READY 下 `2`/`v`/W 开始；STAND 下需 R/lane 回 READY；`8` 站定；`0` 被动）。
- 环境仍是 F160 交付资产：`env/robot.xml`（27.512 kg）、`env/meshes/`、`env/harness_mj.py`、5 ms implicitfast/elliptic/impratio10、原生 affine PD、armature .01、frictionloss .5/.15、圆柱+STL 轮；`models/f160_v453/` + `models/v449/`。
- 地形在静态子体 → `sim.contact_scan()` 覆写为"轮 vs 所有非机器人地形"（修正老 FSM 曾漏静态楼梯体 → F160 摆腿限位/Trot 问题）。
- 确定性：`reset_lane` 清 ctrl/qacc/qfrc/xfrc/time + `mj_forward` 后**清零 qacc_warmstart**（fresh vs 复用 FSM 一致；修复了复跑顺序依赖导致的 flightB/flightC 掉）。
- 限制确认：F160 只上楼梯/前向（旧石阶 30 cm、平地转向/倒车/下楼梯不行 → 由 v449 负责）；v449 在 F160 plant 上满 W=1.2 的 flightB/flightC 会掉（用 0.7/1.0），从顶平台正下 steep 台阶 wide/long 会摔（下坡道 OK）；无 GETUP；STAND 后需 R/lane；无自动对正/停顶；SIM_ONLY。

## 2026-12-21 晚（第三轮）：手柄不使用 R3

用户："新合一模型不要用 r3 切换，我手柄没有 r3"。
- 新增 `unified_fsm/gamepad.py`（从老 Gamepad 拆出，**重写映射**）：**BTN 表不含 r3/l3**；`△`(0x133, Xbox Y)=F160、`□`(0x134, Xbox X)=v449、`○`=站定、`×`=松杆、`Select`=PASSIVE、`Start`=重置、`L1/R1` 与 D-pad ←/→=上一/下一 lane、D-pad ↑=重置、↓=spawn、左/右摇杆+L2 精细。**R3/L3/R2 不使用**；没有 R3 的手柄也能用 △ 切 F160。
- `unified_fsm.py`：新增 `handle_pad_action` / `cycle_lane`、`--no-gamepad`/`--gamepad-dev`/`--gamepad-debug`；GUI 自动识别手柄（P3 DualSense：`[pad] connected ...`）；按键帮助不再出现 `v/R3`，改为 `v/△`；headless/script 不读手柄。测试 `test_unified_fsm.py` 增 `test_gamepad`（映射无 R3、△=F160、□=v449、轴/精细、pad 动作序列）与静态断言 → **55 OK / 0 FAIL**。
- 老 FSM（legacy）未改；新 FSM 的 `README`/帮助/文档全部无 R3 切换。

## 证据（`unified_fsm/eval/`）
`test_unified_fsm.log`（55 OK/0 FAIL）、`p3_cli_smoke.log`、`p3_gui_unified.log`、`probe_oldterrain_both.log`（v449/F160 老地形初探）、`probe_oldterrain_v2.log`（F160 8-at-top 扫时 + v449 下台阶/速度）、`probe_f160_flightB_flat2.log`（flightB 起点扫）、`probe_flightC_newbase.log`（flightC 定基线扫）、以及原型/诊断脚本。

## 2026-12-21 晚（第四轮）：按 `AS2W-v454-F160-Unified-SIM_ONLY-r2.zip` 重新部署（默认模型 = v454）

交付包（`04-部署/交付包/AS2W-v454-F160-Unified-SIM_ONLY-r2.zip`，8 文件）已并入 `unified_fsm/models/v454_r2/`：`v454r2.onnx` SHA `259d841fa0066bfa4d33ea91a97419793c35b6deb094bdbedc27c43cc201c9ee`（= manifest）、`manifest.json`、`actual_runtime_flags.json`、`README.md`、`build.py`/`smoke.py`/`smoke.csv`/`r1_reference.csv`。manifest：`parent=v449`、`up=v453 F160`、`changed_actions_per_256={flat:0,down:0,up:256}`、`unchanged_outside_up=true`；flags：`wheel_kd_sim=1`、`up_training_wheel_kd=2`、`training_equivalent=false`、`motion_gate=CLOSED`、`hardware_enabled=false`。

- **v454 = 一个合一模型**：同 v449 接口/外层路由/停车/切换保护；**上楼梯分支改为 F160 直连**（取消旧 vx 0.48 裁剪、镜像、转向注入、动作差动）；**平地/下坡 = v449 不变**（80 拍 flat 对拍 action/qpos 最大差 0.0）。
- **部署进新 FSM**：默认 `model=v454`（`2`/□/W）；`v`/△ = F160 直连（v453）；`--model v449` = legacy 对照（无按键；满 W 1.2 + 旧石阶）。v454 满 W→vx **0.60**（`--fwd-max`；反向/横移/转向不裁；包 smoke 域 0.30–0.80）；腿 kp55/kd2、轮 **kd1**；342+mem4；**零杆停车/保持**（v449 同款停车网络；走 1.5 s 松杆 2.5 s 只滑 0.042 m）。
- **实测（P3，`tests/test_unified_fsm.py` 56 OK / 0 FAIL）**：v454 flat 满 W dx +1.73 m/3 s（vx .61）；half W→vx .30；沙 +3.23 m；泥反向 −1.73 m；倒车 −1.01、横移 +0.82、转向 +1.39 rad；**v454 上楼梯（满 W→.60 → 松杆停 → 8 站定）**：lab drive 4.3 s → (2.18,−3.15,1.06) FS up_min .92；wide 7.8 → (5.69,−10.54,1.26) up .94；long 6.2 → (−1.39,−4.99,1.80) up .91；flightB 2.9 → (−8.92,−1.98,.60) up .97；flightC 3.85 → (−8.65,−6.24,.64) up .95；全部 FACTORY_STAND 在平台。F160 直连（v/△）原 8 项仍 OK；gamepad □=v454 △=F160（无 R3）OK；CLI v454 flat / v454 lab / F160 lab OK。
- **边界**：v454 旧石阶 30 cm 会倾停（v454 上分支=F160 OOD）→ 用 `--model v449`（实测 stones y+5.03）；v454 满 W 平地 0.6 m/s（比旧 v449 1.2 慢；`--fwd-max 1.2` 可恢复但窄梯风险）；F160 训练 kd2/接触限位/jam_brake 未对齐（包明示 `training_equivalent=false`）；包为 SIM_ONLY（`hardware_enabled=false`, `motion_gate=CLOSED`），**禁止实机替换**；无自动停顶；v454 上车时机：到顶/平台附近松杆（lab 4.3 s、wide 7.8、long 6.2、flightB 2.9、flightC 3.85；太晚可能走坡/掉）。
- P3 `/home/robot/unified_fsm` 同步 + GUI 重启（默认 v454）；日志 `unified_fsm/eval/`；GitHub `main` + tag `unified-fsm-v454-r2-20261221`。


## 2026-12-21 晚（第五轮）：GUI 视角默认跟随狗头（底部中央、方向=狗头 yaw）；`c`/`C` / 手柄 `PS` 切换视角

用户："能不能视角一直保持狗头是在底部中央，视角方向和狗头转向一致，按键切换当前视角"。
- **chase（默认，`--view chase`）**：MuJoCo free 相机 `azimuth = degrees(平滑后的机身 yaw)`（实测 az=0 = 相机在 −x 看 +x = yaw0 的狗后，故 az=yaw_deg 即镜头在狗后、方向与狗头一致）；`lookat = base + 前向×0.75 + (0,0,0.42)`，`distance 3.2`，`elevation −27°`；yaw 平滑（最短角，τ=0.09 s，跨 ±π 正确）。投影：机身基准 (51%,80%)、轮 (51%,95%)、头顶 (51%,70%) → 狗头在画面底部中央、前向视野朝狗头朝向。截图：`unified_fsm/eval/view_chase_spawn.png`、`view_chase_flat.png`、`view_chase_lab_render.png`；XTest 实按 `3` + `W+Q` 2.2 s 后 `view_chase_flat_after_turn.png`（世界随转向旋转、狗头仍底部中央）。
- **free（`--view free`）**：原 overview 自由视角（鼠标拖拽/滚轮，lookat 跟狗头）；从 chase 切到 free 保留当前相机姿态；再按切回 chase 平滑对准狗头 yaw。
- 切换：键盘 **`c`/`C`** 或手柄 **`PS`/Guide**（`gamepad.py`: `ps → camera`；`×` 仍松杆）；`[view]` 日志打印当前模式/切换结果；`--view chase|free`。仅 GUI；headless/script 无相机；**不参与控制/状态机**（step 不读相机）。
- 附带修复：GLFW 窗口给字母键是大写（`W/A/S/D/Q/E/G`），`key_cb`/stdin 现在 `ch.lower()` 传给 `handle_key`（之前 GUI 窗口里这些键不生效；XTest 实按 W+D/Q 验证已生效 → `[model] -> v454 ... (stick W)`）。
- 测试：`tests/test_unified_fsm.py` **57 OK / 0 FAIL**（新增 `test_camera`：az=狗头 yaw、lookat、平滑速率/收敛、±π 跨绕；gamepad PS=camera）。实测 P3：GUI 启动 `[view] mode=chase`、`[pad] connected ...`、0 error；XTest 按 `c` → `[view] -> free ... 当前 az=0 el=-27 dist=3.20`，再按 `c` → `[view] -> chase`；`3`+`W+Q` 行走/转弯 → 相机随动（截图）。
- P3 GUI 当前：PID 2553818（默认 chase、lane spawn、READY、v454）；GitHub `main` + tag `unified-fsm-chase-view-20261221`。

## 2026-12-21 晚（第六轮）：GUI 每拍「手柄数据 + 仿真数据」CSV 日志（默认自动落盘）

用户："我刚刚手柄操控fsm的仿真log的日志有吗（手柄数据，仿真数据）"。
- **如实**：用户 21:55 那次手柄操作**没有逐拍数据**（当时 GUI 只打事件级 gui.log）：事件日志显示 3 次 `[model] -> v454 ... (stick W)` → `[model] -> PASSIVE (upright<0.53 guard)` → `[lane] spawn ... READY`（约 21:55，之后 GUI 被关闭/退出，无 Traceback）。该事件日志已存 `eval/p3_gui_user_pad_attempts_2155.log`；逐拍手柄轴/仿真轨迹未记录，无法补回。
- 新增 **TickLogger**（`unified_fsm.py`）：GUI 默认每 20 ms 写一行 CSV 到 `unified_fsm/logs/gui_YYYYmmdd_HHMMSS.csv`（`--log-csv PATH` 指定，`--no-log` 关闭；启动/关闭打印 `[log] ...` 与 `[log] wrote N rows`）；37 列：`wall_time, sim_t, dt_loop, state, prev_state, model, lane, x, y, z, yaw, upright, tilt, vx, vy, cmd_vx, cmd_vy, cmd_wz, stick_vx, stick_vy, stick_wz, pad_connected, src, pad_vx, pad_vy, pad_wz, ax_lx, ax_ly, ax_rx, ax_l2, pad_actions, view_mode, cam_az, cam_el, cam_dist, router_up, settle_left`。`telemetry` 增 `cmd`（该拍真实送入策略的指令：v454 满W→0.60、F160 settle 0→0.45、航向保持等）。
- 验证（P3 虚拟手柄 `pad_sim_new.py`，`--gamepad-dev /dev/input/event22`，`--log-csv logs/test_pad_session.csv`）：**1320 行 / 37 列**；`pad_connected=1` 825 行；`src=pad` 188 拍；`pad_vx` 最大 1.2；`pad_actions` 记录 `triangle→f160, circle→stand, start→reset, square→v454, ps→camera, cross→stop, circle→stand`；状态覆盖 `(v454,FLATWALK) 314 / (v454,FACTORY_STAND) 595 / (v454,READY) 270 / (f160,F160WALK) 55 / (f160,FACTORY_STAND) 50 / (f160,READY) 36`；x 0→1.79 m，yaw −0.09..0.03；0 error。样本：`eval/p3_gui_pad_sim_session_sample.csv`、`eval/p3_gui_pad_sim_session.log`、`eval/p3_gui_pad_sim_vpad.log`。
- 测试 `test_logging`：telemetry `cmd`（v454 满 W=0.60；F160 settle 0→0.45）与 `TickLogger` CSV 表头/写入 → **59 OK / 0 FAIL**。
- P3：GUI 已重启（PID 2554840，真实 DualSense，chase，spawn READY），自动日志 `logs/gui_20261221_220028.csv`（启动 `[log] ... -> ...`；已存首段时间样本 `eval/p3_gui_live_session_start.csv`）。之后每次手柄操作都会逐拍记录（含手柄轴/指令/按键 + 仿真遥测 + 相机）。GitHub `main` + tag `unified-fsm-ticklog-20261221`。

## 2026-12-21 晚（第七/八轮）：关闭 MuJoCo 窗口后，终端显示仿真 log 完整保存地址（默认 `--console-log path`；`full` 可选全量打印）

用户："我需要关闭mujoco窗口以后，终端显示仿真log（要全）" → 随后澄清 "我需要关闭mujoco窗口以后，终端显示仿真log保存地址（要全）"。
- **默认 `--console-log path`**（`finally`：窗口关闭/Ctrl+C/SIGINT）：`ticklog.close()` 后打印 `[log] ===== 仿真 LOG 保存地址（完整路径）=====`、`[log] 逐拍 CSV（全量，N 行 x 37 列，bytes）: <绝对路径>`、`[log] 摘要: rows=... state_counts={...} pad_ticks=... pad_actions=[...] end=(...)`、`[log] 终端/事件 log 保存地址: <stdout 文件（若重定向）或控制台滚动输出>`、结束分隔。`TickLogger.path` 强制 `os.path.abspath`（`--log-csv` 相对路径也打印绝对路径）。启动时也打印 `[log] 每拍手柄+仿真 CSV（全量 37 列, 50 Hz）-> <绝对路径>`。
- `--console-log full`：地址块 + `===== FULL SIM LOG BEGIN (N rows x 37 cols) =====` + **header+全部 N 行原样** + `END`（不截断）；`summary`：只打一行摘要；`none`：不打；`--no-log`：不保存 CSV、不打印地址。事件行（`[model]/[pad]/[view]/[lane]` 等）运行中已实时在终端；关窗后给出保存地址。
- 实测（P3）：
  * 默认 path：`xsend.py 3` + W+Q 1 s → WM_DELETE 关窗 → 终端：`[log] wrote 856 rows -> /home/robot/unified_fsm/logs/test_close_path.csv`、`===== 仿真 LOG 保存地址（完整路径）=====`、`逐拍 CSV（全量，856 行 x 37 列，132292 bytes）: /home/robot/unified_fsm/logs/test_close_path.csv`、摘要、`终端/事件 log 保存地址: /tmp/gui_close_path.log`、0 error（`eval/p3_gui_close_path_log_sample.log/.csv`）。
  * `--console-log full`：909 行 → 地址块 + BEGIN + 910 行（header+909） + END，`csv rows==body lines: True`（`eval/p3_gui_close_full_log_sample.log/.csv`）。
- 测试 **60 OK / 0 FAIL**（`TickLogger.summary`）；`run.sh` 是 `exec python` → 在终端 `./run.sh` 运行时 stdout 直达该终端；若后台 `> gui.log` 启动，关窗后全量显示地址块会写进 `gui.log`，可在终端 `tail -f /home/robot/unified_fsm/gui.log` 查看。P3 原文件：`/home/robot/unified_fsm/logs/gui_YYYYmmdd_HHMMSS.csv`。GitHub tag `unified-fsm-console-log-path-20261221`。

## 2026-12-22：按 K1012 m120 资产把默认 v454r2 换成 K1012 诊断版（SIM_ONLY，非训练等价）

用户："已将 K1012 m120 完整训练资产从 P3 取回本地……换成这个 v454r2 试试"。
- 资产：`02-训练/权重/K1012_m120_SIM_ONLY/` → `unified_fsm/models/k1012_m120/`：`v454r2.onnx`（**f4e580e7f91d2120b90413b4ac7c8f99e819cfb02bb372f9482e44a72c8571c2** = `diagnostic_only/v454r2.onnx`）、`policy.onnx`（native **b82585670cb6a33ea575550f4268789aaa0675b3fd0f87fcdbf6f5f404c4e017**）、`manifest.json`（parent=v449 `1bda23a2…`, up=native `b8258567…`, changed flat=0/down=0/up=256, motion_gate=CLOSED, hardware_enabled=false）、`build.py/export.json/identity.json/train_config.json/README.md`。`unified_fsm.py` 启动时做 5 个 SHA 校验（f160 v453、v449、v454 K1012、v454_old、K1012 native）。
- 代码：默认 `V454_POLICY` → `models/k1012_m120/v454r2.onnx`、`V454_SHA=f4e580e7…`；新增 `V454_OLD_POLICY/SHA`（旧 v454r2 259d841f…）、`K1012_NATIVE_POLICY/SHA`；`--model v454_old`（旧 v454r2，up=v453 F160）保留 fallback/A-B；`v`/△ 仍 v453 F160 直连（`--model f160`）；`--model v449` legacy。Banner 明示：K1012 diagnostic wheel kd1（training kd2 → NOT training-equivalent）、SIM_ONLY、hardware_enabled=false、motion_gate=CLOSED、left-front stance band 9.5% 待复核；`[k1012]` 行列出 native 合同（leg 55/2、wheel kp0/kd2、alpha .6、max wheel .65、jam_brake 0、native_wheel_servo true）。
- 合同差异如实：`diagnostic_only/v454r2.onnx` 按包 README 是 "memory wrapper for the v454 FSM kd1 diagnostic"；K1012 训练 wheel kd=2.0 → 本次为 **kd1 诊断**、`training_equivalent=false`；未继承旧 v454 actual_runtime_flags；未做 C++ parity/髋符号审计/双引擎验收/现场授权 → **不得实机**；m120 左前腿承重姿态带内率 9.5% 待复核；包 eval `wrapdiag_F120_k500.json`：long/lab 6/6、wide .45 6/6、wide .3 seed4 倾停；`nine_k500.json` 12/12 true 仅 k500 短筛且 `promotable=false`。
- 实测（P3，`tests/test_unified_fsm.py` **63 OK / 0 FAIL**，`eval/test_unified_fsm.log`）：flat 行为与 v449 一致（80 拍 parity 0）；K1012 满 W→0.60 上梯：top_t lab 3.66 / wide 6.62 / long 4.72 / flightB 2.32 / flightC 2.70 s；drive→松杆→8 站定：lab 4.3 s→(2.46,−3.17,1.05)；wide 7.6→(5.77,−10.40,1.25)；long 5.4→(−1.33,−5.15,1.81)；flightB 2.65→(−8.68,−2.05,.60)；flightC 3.3→(−8.65,−6.32,.63)，全部 FS 在平台、up_min .93–.98；速度扫 .3/.45/.5/.6/.8 五梯可上（long .45 up_min .71 略晃）；**vx 1.2 五梯倾停**；flightC drive 3.6 s 过冲掉（3.2–3.4/3.9 可）；旧石阶 30 cm 仍不行（--model v449）；`--model v454_old` lab 4.7 s→FS 平台 OK；F160 v453 直连 8 项仍 OK；CLI smoke：v454 flat/lab/flightB/flightC、F160 lab、v454_old lab 全 FS。
- 交付包原件不动（`02-训练/权重/K1012_m120_SIM_ONLY/`）；我们的副本 `models/k1012_m120/`（v454r2.onnx/policy.onnx/manifest/build/export/identity/train_config/README）。
- P3：/home/robot/unified_fsm 同步；GUI 重启 PID 2770381（默认 v454=K1012 m120，chase，spawn READY，自动 log `logs/gui_20261222_124422.csv`）；0 error。GitHub tag `unified-fsm-k1012-m120-20261222`。

## 2026-12-22（午）：默认 K1012 v454 平地太慢 → 全 W 上限 0.60 → 0.80（平地 vx .61→.76 m/s；上梯仍稳）

用户："默认用 K1012 v454 然后为什么平地速度这么慢"。
- 原因：`V449Pilot` 包装的平地分支虽 = v449（旧 v449 满 W 1.2→vx 1.00 m/s），但 2026-12-21 为旧 F160 上梯分支把全 W 限制到 `--fwd-max 0.60` → 平地实际 vx≈0.61 m/s。K1012 上梯分支（native）训练 stair vx 0.30–0.45，但本环境实测可到更高。
- 实测（P3）：flat cmd→vx：.60→.61、.70→.66、.80→.76、.90→.85、1.00→.95、1.10→.99、1.20→1.00 m/s（dx/3 s：1.73/1.88/2.14/2.39/2.65/2.77/2.82 m）。上梯 12 s 直线 sweep：**.80/.85 五梯可上**；.90 long 倾停；1.00 lab/wide/long 倾停、flightB/C 可；1.10 混合（lab/wide/flightB/flightC 可、long 倾停）；1.20 五梯全倾停。上限 .80 时 stop→8 窗口（drive→松杆 1.5 s→FS 1.6 s）：lab 3.7–4.4 s 可；wide 6.84–7.14 s 可（6.24–6.74 过早松杆会掉）；long 4.84 s 可、4.94/5.04 掉、5.14–5.54 可（非单调）；flightB 1.84–2.74 可；flightC 2.44–3.04 可。.85 时窗口更窄（lab drive 3.0–3.6 多掉；wide 5.4–5.8 掉；long 3.8–4.4 掉；flightB 2.1+ 掉）→ 不选默认。
- **决定**：默认 `FWD_MAX=0.80`（`--fwd-max`；`v454_old` 仍固定 0.60 上限 `FWD_MAX_OLD`；`--fwd-max 1.2` 仅平地可到 v449 原速 vx≈1.00 m/s / dx+2.82 m，但上梯会倾停，文档明示不要用于楼梯）。同步更新测试：flat 满 W dx +2.14/3 s、vx .76；half W（.6→cmd .40）dx +1.27；上梯 drive lab 4.1 / wide 7.0 / long 5.3 / flightB 2.3 / flightC 2.7 s 全部 FS 平台；telemetry cmd v454 满 W→0.80；CLI smoke 通过。**63 OK / 0 FAIL**。尝试过的 router-aware 方案（`pilot.memory[0]` 为 0 时 1.2/为 1 时 .6）在 lab/long/flightB/flightC 上因 memory 在楼梯中回翻到 0 导致 1.2 冲梯倾停 → 放弃（证据 `probe_k1012_adaptive.log`），不做场景/记忆门控，保持单一全局上限。
- P3：/home/robot/unified_fsm 同步；GUI 重启 PID 2783749（默认 v454 K1012、满 W→0.80、chase、spawn READY、自动 log `logs/gui_20261222_125334.csv`）；0 error。证据：`eval/probe_k1012_speed2.log`、`eval/probe_k1012_080.log`、`eval/probe_k1012_adaptive.log`、`eval/test_unified_fsm.log`、`eval/p3_cli_smoke.log`。GitHub tag `unified-fsm-k1012-fwd080-20261222`。

## 2026-12-22（午2）：按用户要求"平地策略不限速"——默认 FWD_MAX=1.20（vx≈1.00 m/s）；上梯用显式慢速 z / L2 / --slow / --fwd-max 0.8

用户："我要求平地策略不限速"。
- 改动：`FWD_MAX` 0.80 → **1.20**（= v449 原范围；v454 平地分支=v449，满 W cmd 1.20 → 实测 vx≈1.00 m/s，3 s +2.82 m；half W cmd .60 → +1.73 m）。`v454_old` 同样默认 1.20（`FWD_MAX_OLD` 移除）。
- **慢速（上梯用，显式操作，无自动场景/记忆门控）**：键盘 **`z`** 切换 `slow`（stick ×0.5 → 满 W vx **0.60**；`[slow] ON/OFF` 打印；`--slow` 启动即慢速；只作用于 FLATWALK 的 v454/v454_old/v449，F160 直连不受影响）；手柄按住 **L2**（精细 ×0.4 → vx **0.48**）；或 `--fwd-max 0.8`（stair-safe preset；flat vx≈0.76）。`telemetry` 增 `slow`；`FWD_MAX` 默认 1.20；banner `[keys]` 增 `z=慢速×0.5(上梯: vx→0.60)`、`[pad]` 注明 L2 上梯。
- 权衡（如实）：K1012 full W 1.2 直线上梯会倾停（cap 扫：.80/.85 五梯可上；.90 long 倾停；1.0 lab/wide/long 倾停；1.1 混合；1.2 全倾停；见 `probe_k1012_speed2.log`）。故默认全 W 只用于平地/下坡；**上梯前按 z（或手柄 L2 / --slow / --fwd-max 0.8）**。慢速 z（cmd .60）的上梯 timing 与先前 0.60 验证一致：lab 4.3 / wide 7.6 / long 5.4 / flightB 2.65 / flightC 3.3 s → 松杆 → 8 全 FS 平台（up_min .93–.98）；`--fwd-max 0.8` 时 4.1/7.0/5.3/2.3/2.7 s；L2（vx .48 ≈ .45–.50 域）速度扫 .45/.5 五梯可上，按 .45–.50 节奏（未逐档测 FS 窗口，优先 z / --slow / --fwd-max .8）。
- 测试 **64 OK / 0 FAIL**（+`test_slow_mode`：z ON→cmd .60/dx 1.73，OFF→cmd 1.20/dx 2.82；flat full W 断言 +2.82/vx 1.00/cmd 1.20；half W +1.73；上梯用 slow z timings；`--slow` CLI smoke；v454_old slow；sand full W x+5.23；telemetry `slow`）。
- P3：GUI PID 2784614（默认 K1012 v454、FWD_MAX 1.20 平地不限速、z 慢速、chase、spawn READY、log `logs/gui_20261222_125717.csv`；另有两个旧 GUI 实例已清掉，旧日志 `gui_20261222_124422.csv`（5.57 MB）与 `gui_20261222_125334.csv`（1.68 MB）保留）。GitHub tag `unified-fsm-k1012-flat-unlimited-20261222`。

## 2026-12-22（下午）：按 `deploy_k1012_m120_20261222_DRY_RUN_ONLY.tar.gz` 的模型/合同对齐（模型同字节；DRY_RUN_ONLY，不做 CPRO/真机）

用户："换成这个：`X:/Items/as2w-ultra/04-部署/交付包/deploy_k1012_m120_20261222_DRY_RUN_ONLY.tar.gz`"。
- 部署包 `tree/models/k1012_m120/policy.onnx` SHA = **f4e580e7f91d2120b90413b4ac7c8f99e819cfb02bb372f9482e44a72c8571c2**，与之前 `v454r2.onnx` **同字节**（`policy.onnx == 旧 v454r2.onnx`）→ 运行时模型/行为不变：默认 K1012 v454，平地不限速 1.2（vx≈1.00）、上梯 z 慢速×0.5 / L2 / --slow / --fwd-max 0.8。
- 资产并入 `unified_fsm/models/k1012_m120/`：`policy.onnx`（deploy canonical）、`native_policy.onnx`（原 native 1.07MB 改名）、`deploy.yaml`、`parity_tape.csv`（378 行）、`tape_meta.json`、`README-K1012-M120-DEPLOY.md`、`provider_reference/`（manifest/README/SHA/verify/evidence/reference contract/export/identity/train_config；跳过重复大文件 zip/v454r2/v449/native 副本——`native_policy.onnx` 即 reference/policy.onnx 同源）；证据并入 `unified_fsm/eval/deploy_k1012_m120_20261222/`（`README_交接.md`、`MANIFEST.json`、`SHA256SUMS.txt`、`evidence/`、`kit_README.md`、`README-K1012-M120-DEPLOY.md`）。
- 合同对照（deploy.yaml vs 本 FSM 运行时，测试 `test_deploy_k1012_contract`，全部 ✔）：腿 stiffness 55、damping 2；轮 stiffness 0、damping 1（= wheel kd1，v449-FSM **诊断**；训练 kd2 未对齐）；default_joint_pos [−.15,.6,−1.2 ; +.15,.6,−1.2 ; … ; wheels 0]（= FLAT_DEFAULT）；obs 342/action 16/memory 4/初始 zeros/step 0.02；raw ratios hip .5、thigh/calf 1、wheel .5；leg_scale .25；wheel_scale 10；action_clip 100；wheel_target_clip 500（wrapper 自身）；vx [−0.8,+1.2]、vy ±0.4、wz ±0.8；accel (4,3,6)、decel (5,3,6)；fall_gravity_z −0.53；**不按路由/memory 自动降速**（本 FSM 默认全 W 1.20 不限速；z/L2 是用户显式慢速，非自动门控/不改模型）；memory 初值/回填、history 6×57 最新在前等沿用 V449Pilot 同合同（deploy C++ 端口已做 378 帧 oracle parity）。
- 包状态/门禁（如实，写进 banner `[deploy]` 与测试）：`package_status=DRY_RUN_ONLY`；source `SIM_ONLY`；`motion_gate=CLOSED` / `dry_run_only`；`hardware_enabled=false`；`hardware_runtime_certified=false`；`hardware_motion_clearance=NOT_CLEARED`；`sim2sim.status=missing`（无新 N/P/W 闭环 trace）；x86 offline only：CTest 2/2、audit `AS2W_K1012_M120 AUDIT PASS` + `HIP FRAME: map hip sign=1`、C++/oracle parity 378 帧×5 场景 pass。**不是 READY；未做 CPRO 构建/CTest/audit/parity/dry-run、未做 HDC/LowCmd/ReleaseMode/SelectMode、未做任何机器人动作/未申请运动；kit 是 fail-closed 存根（-go 退出 3）**。源包证据：满杆 1.2 完整 FSM 登顶 9/18（long 0/6、lab 4/6、wide 5/6）；外部降 0.32 的 16/18 不作默认能力；左前腿姿态带 9.5% 待复核 —— 与本地诊断一致（本地 .80/.85 直线可上、1.2 上梯倾停）。
- 测试 **66 OK / 0 FAIL**（+2：deploy.yaml vs runtime 合同逐项、deploy 包 gate/x86 证据 378 帧）；CLI smoke：v454 flat 默认 1.2（x 7.62, vx .996）、lab --slow 4.3→FS、flightC --slow 3.3→FS、F160 lab→FS 全过。
- P3：/home/robot/unified_fsm 同步（models/k1012_m120 + eval/deploy_k1012_m120_20261222/）；GUI 重启 PID 2871649（默认 k1012_m120 deploy policy.onnx；banner `[deploy]` 已显示；chase/spawn READY；自动 log `logs/gui_20261222_163517.csv`；0 error）。旧 12:57 GUI log（`gui_20261222_125717.csv`，113 MB）保留。GitHub tag `unified-fsm-k1012-deploy-dryrun-20261222`。

## 2026-12-23：W2.1 soup75 接入 FSM 试测（--model soup75 / 键 b / SOUP75WALK）+ W2.2 下阶段方案

用户给出 W2.0/W2.1 阶段总结并要求："给出下阶段方案；能不能在 fsm 里面替换这个 soup75，我想测试下这个权重"。
- **接入（已完成）**：`unified_fsm.py` 新增 `W2Pilot`（直接 342→16、无 memory、W2 合同）+ `--model soup75`（别名 w2/w2soup75）、键盘 **`b`** 切 soup75、脚本状态 `SOUP75WALK`、`--w2-fwd-max`（默认 1.20）、`z` 慢速×0.5（满 W→0.60）、`--policy-w2`；`_enter_walk("soup75")` 用 F160 增益（腿 55/2、轮 kd2）、`settle=0`、heading hold（显式 wz 优先）；`F160WALK` 状态复用（telemetry model=soup75）；`--model` 默认仍 **v454**（未改默认）；banner 增 `[w2]` 行；`W2_SOUP75_SHA=90402542…` 启动校验。资产 `models/w2_soup75/{policy.onnx(1,067,035 B, SHA 90402542…), export.json, train_config.json, model.pt(2,308,929 B, SHA e0cab68e…)}`；证据 `eval/w2_soup75/{unified_contract_v1.json, w2_soup_75_eval.csv, REPORT_W2_1_STAGE.md, REPORT_W2_1_DAG2.md, REPORT_W2_2_A_TEACHER_CONTRACT_AUDIT.md, REPORT_W2_2_B_CRITIC_PRETRAIN.md, probe_soup75.py, probe_soup75_fsm.log}`。
- **W2 合同要点**（与 v454/F160 诊断合同不同，代码独立 W2Pilot 分支，不混）：342 obs = 6×57 最新在前（无 memory）；frame: gyro×.25, gravity, **command×[2.0,2.0,0.25]**, q−default（轮 q 清零）, dq×.05（含轮）, last_action=上一拍裁剪后 raw student action；reset 第一帧复制 6 帧；leg target=default+0.25a；wheel dq=10a；**alpha=1.0（无 EMA）、无轮 cap、无 soft limits**；clip ±100；腿 55/2、轮 0/2.0。W2.1 评估协议：flat 直/倒/侧/转/零各 6/6；lab/long at vx .45/.6/1.0/1.2 6/6（settle=0、drive 4.7/6.1、heading hold、FACTORY_STAND 2.6 s）；wide 9.0 s 6/6（修正协议）；flightB 1/6、flightC 0–1/6、第二仿真器 1.8 m 0/2。
- **FSM 实测（P3，`probe_soup75.log`）**：flat straight .3 → vx .31（dx +.91/3s）；**满 W 1.2 → cmd 1.2 但 vx≈.61（dx +1.77/3s）**——soup75 平地步态饱和 ~0.6 m/s（W1 平地老师），比 v454 不限速 1.0 m/s 慢；reverse −.3 → dx −.74（vx −.25）；strafe .3 → dy +.69；turn wz .4 → dyaw +.62/2s（无 heading 干扰）；zero 2 s 保持 0；**lab 满 W 1.2 drive 4.7 s → 8 FS 平台 (2.92,−2.95,1.00) up_min .91；long .6 6.1 s → (−1.03,−4.94,1.81)；wide .6 9.0 s → FS 平台；flightB/C 8 s .6 仍摔**（与 W2.1 一致）。→ soup75 在 FSM 里 = 平地方向全 + lab/long/wide 上梯都能用的真正"全地形合一"试测权重；但平地只有 ~0.6 m/s、flightB/C 不行、W2.1 非候选。**v454 仍是默认（平地不限速 1.0）；soup75 仅试测；SIM_ONLY，未授权真机/部署，未改任何硬件增益/训练合同。**
- **测试 70 OK / 0 FAIL**（+4：`test_soup75_model`：contract/export；flat all-dir；stairs lab 1.2 4.7 s + long .6 6.1 s → FS on platform；CLI smoke `--model soup75` + `SOUP75WALK` flat .3 & lab 1.2 4.7 s）。CLI 日志 `eval/p3_cli_smoke_w2.log`。
- **P3 GUI**：以 `./run.sh --model soup75 --lane lab` 启动（PID 3659463；READY；自动 log `logs/gui_20261223_143606.csv`；0 error）。键：`b`↔soup75、`2`/□→v454、`v`/△→F160、`z` 慢速×0.5；`--fwd-max` 只影响 v454，`--w2-fwd-max` 影响 soup75。用户可直接用 `--model soup75` 试手感/原地转/侧移/倒车/lab 爬梯（drive 4.7 s @1.2、6.1 s @long、wide 9.0 s；到顶松杆/8）。
- **下阶段方案（W2.1→W2.2，建议）**：
  1. **现在（FSM 侧）**：用 `--model soup75` 做 FSM 闭环手感/回归（默认 heading hold；建议再测 no-heading、legacy 沙/泥/碎石、低速 creep、急停/零杆），只作报告，不改训练门；**平地不限速仍用 v454**；soup75 若要候选需先把平地速度/动作幅度与 W1 门对齐解释清楚（当前满 W 仅 .61 m/s，可能因 W2 平地老师域为 .3–.6）。
  2. **W2.2-B 收尾**：等 critic-only 1024 env 预训练跑完 100 iter（当前 r02 reward-scale .01，EV .16→.92 波动，25-iter 已存 `w2_2/ckpt/w2_critic_pretrain_1024e_r02`；actor/estimator `torch.equal` 不变，SHA e0cab68e…）；核验 overall/分地形 EV、value loss/return/adv 尺度、权重不变性 → 冻结 critic r02（**不扩到 200+ 直到短筛证据**）。
  3. **W2.2-C 约束 PPO 短筛（按 `w2_2/configs/w2_2_c_ppo_plan.json`）**：父点 soup75 冻结参考；1024 env；actor lr 1e-6、critic 1e-4、clip .1、target KL .005、γ .99/λ .95、reward-scale .01；阶段 20→50→100→200 iter；**先"无新奖励"对照**（W1 flat base：track/posture/tilt/alive/fall），看自然漂移；再一次只加一个变量：① K1012 m20 native teacher anchor（楼梯帧）② stair progress/stall/contact 奖励 ③ frozen-soup75 KL/behavior anchor。**每阶段后统一评**：flat strict 9/9、gait 15（13/15 为达标线）、lab/long 6/6、wide/stones、flightB/C（report-only 直到 gates 过）、第二仿真器 quick、10/20 levels；`actor_unchanged`/权重不变性、无 NaN/KL 爆；不达门即回滚 soup75，不选种子、不放宽门。
  4. **数据/课程（RL 平台期时）**：flightB（教师侧也 1/6，m120 native 4/6 → 用 m120 native 标签做 DAgger/混合）、flightC（**学生侧失败**，m20 教师 5/6 → 用 m20 native flightC 标签补 DAgger，勿只加奖励）；保持 native 教师合同产标签、统一 W2 合同训练；教师短板（1.8 m 第二仿真器 0/2；m3120 10/20 专长）单列为教师/域问题，不进 W2.1/W2.2 必须门，另开 10/20 级线。
  5. **FSM/交付侧**：W2.2 候选先过 W2 统一门 + 第二仿真器 quick + FSM 闭环 smoke 后才进入 `--model soup75` 替换/候选评审；继续单一 actor/ONNX、无地形路由/真值输入、SIM_ONLY、不动 FlatSlope454a、不改硬件增益/actual_runtime_flags；**不做真机/部署**。
- GitHub tag `unified-fsm-w2-soup75-20261223`。

## 2026-12-24：W2.4 C2_50 替换 soup75 作为 FSM 里的 W2 试测权重（--model c2_50 / 键 b / C2_50WALK）

用户提供 C2_50 权重路径（ONNX SHA `bac33a72…b3ae1`；PT `af558b2c…`；SIM_ONLY 研究权重；"替换这个权重到 fsm"）。
- 核实：本地 `03-仿真sim2sim/仿真证据/W24-P3-20261224/ckpt/c2_50/export/policy.onnx` SHA = `bac33a7282e2188cc81c1e013a1db9451d7fa29af2be353f9bd45818538b3ae1`（与用户/P3 一致）；export.json: leg_action_alpha 1.0、max_wheel_action_surface_speed 0.0、signed wheel dq、obs_frame 57/history 6/actions 16、masked 18/cmd-blind；train_config 同 W2 合同（342/16）。与 soup75 同一 W2 合同 → 复用 `W2Pilot`（不需要改合同/增益）。
- 代码：`unified_fsm.py` 新增 `W2_C2_50_POLICY`/`W2_C2_50_SHA`、`self.c2 = W2Pilot(...)`；`--model c2_50`（别名 c2/w2/w2c2/w2c2_50）、键 **`b` → c2_50**、脚本 `C2_50WALK`/`C2_50`、`--policy-c2`；`soup75` 保留 `--model soup75` / 键 **`n`**（A/B）；`--w2-fwd-max` 默认 1.20 对两者生效；z 慢速×0.5→0.60；wz 输入优先、否则 heading hold；settle=0；腿 55/2、轮 kd2。banner 增 C2_50 eval/门禁说明。**v454 仍默认**；未改 v454/F160/合同/硬件增益。
- 资产：`models/w2_c2_50/{policy.onnx, model.pt, export.json, train_config.json, export.log}`；证据 `eval/w2_c2_50/`（summary/strict_flat/lane_summary/lane_eval/gate_direct_g6/second_sim_quick/matrix_c2_50/gates_checked + probe_c2_50.py/log）。W2.4 评估：flat 30/30（strict flat 8/9，**knee_x/左前膝未过**）、gait 11/15（fail vx_pos/wz_neg_02/wz_pos/wz_neg）、lab 6/6 at .45/.6/1.0/1.2、long 6/6 .6–1.2（.45 5/6）、wide/stones 6/6、stairs10/20 6/6、flightB 1–2/6、flightC 0–2/6、第二仿真器 flat/vy/wz/rough/obst 2/2、stairs_fwd/down 0/2；gate failed [strict,gait,long,zero,cone] → **promotable=false**；SIM_ONLY，不可上真机/部署。
- FSM 探针（P3）：flat straight .3→vx .32（dx +.95）；满 W 1.2→vx≈.61（dx +1.77；与 soup75 一样平地 ~.6 饱和，比 v454 1.0 慢）；reverse −.75/3s；strafe +.68；turn +.63 rad/2s；zero 保持 0；lab 1.2 4.7 s→FS 平台 (2.92,−3.00,1.00) up_min .91；long 1.2 6.1 s→FS (−.66,−5.03,1.77)；wide .6 9.0 s→FS；stones .6 6.5 s→FS 平台（top .30）；flightB .6 8 s 掉；flightC .6 8 s 单次 FS（W2.4 6 种子 2/6，不当作通过）。
- 测试 **74 OK / 0 FAIL**（+4 `test_c2_50_model`：contract/strict flat 8/9、flat all-dir、stairs lab/long/wide/stones、CLI smoke `--model c2_50`）。P3 GUI：`./run.sh --model c2_50 --lane lab` → PID 190530 READY，自动 log `logs/gui_20261224_101805.csv`，0 error；键 `b`=c2_50、`n`=soup75、`2`=v454、`v`=F160、`z` 慢速。GitHub tag `unified-fsm-w2-c2_50-20261224`。

## 2026-12-24 下午：W2.5 S1 对照臂 `ctrl_200` 替换 C2_50 作为 FSM 里的 W2 试测权重（--model ctrl_200 / 键 b / CTRL_200WALK）

用户提供 W2.5 S1 收尾报告（S1_QUEUE_COMPLETE；研究判负、无阶段过研究门、promotable=false/continue_training=false；ctrl_200 是对照臂 stage-200），要求"将 fsm 里面的权重换成 ctrl_200 看看"。
- 权重：P3 `/home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/w2_5/ckpt/s1ctrl_200/{export/policy.onnx, export/export.json, train_config.json, model.pt, manifest}`。本地 `models/w2_ctrl_200/`；ONNX SHA **`6526562a5915bd00f02f58b1d963a04acf22d6ed9e75608b251bcb13eb432fa3`**；model.pt SHA `28eed9762c9588340acbfc21fc6d2be1e9ea599027b309d80c016e1ffbc89cd9`；export.json: alpha 1.0、max wheel 0、342/6×57、16 actions、masked 18/cmd-blind、onnx 与 P3 一致 → **同 W2 合同**（未改合同/增益），直接复用 `W2Pilot`。
- 代码：`W2_CTRL_200_POLICY`/`W2_CTRL_200_SHA`、`self.ctrl200 = W2Pilot(...)`、`--model ctrl_200`（别名 ctrl200/s1ctrl/s1ctrl_200/w2/w2ctrl）、**键 `b` → ctrl_200**、脚本 `CTRL_200WALK`、`--policy-ctrl200`；**C2_50 保留** `--model c2_50` / **键 `m`** / `C2_50WALK`；`soup75` 键 `n`；`--w2-fwd-max` 1.20 / `z` 慢速×0.5→0.60 对三者生效；v454 仍默认；未改任何权重/合同/增益/硬件。
- 评估（`eval/w2_ctrl_200/`）：W2.5 S1 ctrl_200（w25s1ctrl_200）flat all dirs 6/6 each (30/30)；strict flat **8/9**（knee_x 左前膝未过）；gait **11/15**（fail vx_pos/wz_neg_02/wz_pos/wz_neg）；lab 6/6 .45–1.2；long 5/6 .45、6/6 .6–1.2；wide/stones 6/6；flightB 2/6 .45 1/6 .6；flightC 1/6 .45 2/6 .6；stairs10/20 6/6；second-sim flat/vy/wz/rough/obst 2/2、stairs/down 0/2、rc_climb 4/4；g6 gait 详细同 C2_50 失败集合；`s1ctrl_200` gate/108：gate stairs 12 次 ctrl 11 vs trt 12；108 扩展 ctrl **98/108**（C2_50 66/72；200 trt 90/108）；S1 判负 → **ctrl_200 是对照臂，不是候选、未过研究门；SIM_ONLY，不可上真机/部署**。
- FSM 探针（P3）：flat .3→vx .32（dx +.94）；full 1.2→vx .61（dx +1.76）；reverse −.75；strafe +.70；turn +.61 rad/2s；zero 保持 0；lab 1.2 4.7 s→FS 平台 (2.95,−2.96,1.00) up_min .91；long 1.2 6.1 s→FS (−.69,−4.98,1.78)；wide .6 9.0 s→FS；stones .6 6.5 s→FS；**flightB .6 8.0 s→FS 平台 up_min .96（单次；W2.5 6 种子 1/6，不当作通过）**；flightC .6 8 s 掉（W2.5 2/6）。
- 测试 **78 OK / 0 FAIL**（+4 `test_ctrl_200_model`：contract/strict+gait+flightB/C 计数；flat all-dir；stairs lab/long/wide/stones；CLI smoke `--model ctrl_200`←`CTRL_200WALK`）。P3 GUI：`./run.sh --model ctrl_200 --lane lab` → PID 582595，READY，自动 log `logs/gui_20261224_152751.csv`，0 error；键 `b`=ctrl_200、`m`=c2_50、`n`=soup75、`2`=v454、`v`=F160、`z` 慢速。GitHub tag `unified-fsm-w2-ctrl200-20261224`。

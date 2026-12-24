# eval/ — 新独立 FSM `unified_fsm/`（v454 r2 默认 + F160 直连 + legacy v449；F160-native 环境 + 老 FSM 地形）证据

实现：`../unified_fsm.py`；说明：`../README.md`；设计：`../../docs/unified-fsm-f160-native-20261221.md`。**SIM_ONLY**；无场景自动逻辑。

| 文件 | 内容 |
|---|---|
| `test_unified_fsm.log` | P3 `python tests/test_unified_fsm.py`：**74 OK / 0 FAIL**（env/合同审计、F160 parity 0、READY/STAND、F160 直连老地形 lab 0/±10°/wide/wide+10/long/flightB/flightC → 8 站定、F160 flat、**v454 默认**：flat 满W→vx.60 / halfW / 零杆保持 / 反向/横移/转向 / 沙/泥、v454 flat 分支与旧 v449 80 拍 parity 0、v454 上楼梯 lab(4.3s)/wide(7.8s)/long(6.2s)/flightB(2.9s)/flightC(3.85s) 满W→松杆停→8 站定、legacy `--model v449` flat 1.2 + 旧石阶、v454↔F160 切换、键/lane/tilt guard、gamepad 无 R3 映射 △=F160 □=v454 PS=camera、**camera chase（az=狗头 yaw、lookat 前向/上、平滑/收敛/±π 跨绕）**、`telemetry cmd` + `TickLogger` CSV/summary、**K1012 m120 SHAs/manifest/native contract、flat 不限速（full W 1.20→vx 1.00/+2.82）、slow z（→0.60/+1.73）、v454 K1012 上梯 5 lanes（slow z）、v454_old fallback**、静态审计、CLI smoke） |
| `p3_cli_smoke.log` | P3 headless CLI：v454 flat、v454 lab 上梯→FS、v454 flightB/C 上梯→FS、F160 直连 lab |
| `p3_gui_unified.log` | P3 新 FSM GUI（默认 v454）启动日志：`[unified]`/`[plant]`/`[models]`/`[v454] manifest`/`[f160]`/`[pad] connected ... square=v454 triangle=F160`/`[keys]`/`[lane]`，0 error |
| `probe_v454.log` | v454r2 初探（P3）：flat/steer/reverse/zero-hold（与 v449 一致）；lab/wide/long/flightB/flightC 速度扫 vx 0.3–1.2（lab/wide 1.2 可上；flightB/C 1.2 倾停；long .5/.7/.8/1.0 后段倾停）；lab 零杆停车；旧石阶 1.2 倾停（v454 上分支=F160） |
| `probe_v454_stop.log` | v454 cmd .60 到顶/松杆停车时机：lab top 3.80 s（stop 4.2–4.6）、wide 7.16（7.56–7.96）、long 5.60（6.0–6.4）、flightB 2.48（2.88）、flightC 3.24（3.84）→ 测试用 drive 4.3/7.8/6.2/2.9/3.85 s + 松杆 1.5 s + 8 站定 |
| `probe_oldterrain_both.log` | 更早 v2 初探：v449 老地形 + F160 直连老地形（8-at-top 前） |
| `probe_oldterrain_v2.log` | F160 8-at-top 扫时 + v449 速度扫；v449 wide/long 正下台阶 PASSIVE（限制） |
| `probe_f160_flightB_flat2.log` | F160 flightB 起点 x 扫（−10.20 可用 → lane start）+ F160 flat |
| `probe_flightC_newbase.log` | 定基线后 flightC 扫：F160 x0/drive（−10.35 drive 7.6–8.4）；v449 vx（1.0 可用，1.2 卡顶） |
| `diag_f160_flightB_old.py` / `diag_oldterrain_loads*.py` / `diag_f160_state_diff2.py` | 调试：flightB 顺序/时序、轮载、fresh vs reused 状态（warmstart 问题 → reset_lane 清零 warmstart） |
| `proto_*.py` / `probe_*.py` / `diag_new_fsm_*.py` | v1（简化 8-lane 世界）原型与诊断，保留作历史 |
| `p3_gui_close_path_log_sample.log` / `.csv` / `close_window.py` | **关窗后终端显示 save address 实测（默认 path）**：WM_DELETE 真实关窗（856 行）→ `仿真 LOG 保存地址（完整路径）` + 绝对 CSV 路径 + 行/列/字节 + 摘要 + stdout log 地址；无全文 dump；0 error；`close_window.py` 发送 WM_DELETE |
| `p3_gui_close_full_log_sample.log` / `.csv` | `--console-log full` 模式实测（909 行）：地址块 + `FULL SIM LOG BEGIN` + header+全部 909 行×37 列 + `END`，与 CSV 逐行一致 |
| `probe_k1012_speed2.log` / `probe_k1012_080.log` / `probe_k1012_adaptive.log` / `probe_k1012_speed2.py` / `probe_k1012_080.py` / `probe_k1012_adaptive.py` | **平地提速评估**：flat cmd→vx 表（.6→.61/.8→.76/1.0→.95/1.2→1.00）；上梯 .80–1.10 sweep（.80/.85 五梯可、.90 long 倾停、1.0 lab/wide/long 倾停、1.2 全倾停）；cap .80 的 top/stop/FS 窗口；router-memory 自适应失败记录 |
| `probe_k1012.log` / `probe_k1012_fsm.log` / `probe_k1012.py` / `probe_k1012_fsm.py` | **K1012 m120 v454r2 实测**：速度扫 vx .3–1.2（五梯 .3–.8 可上、1.2 倾停；旧石阶 1.2 倾停）；top_t / stop 时机；FSM 级 drive→松杆→8 站定（lab 4.3/wide 7.6/long 5.4/flightB 2.65/flightC 3.3 s 全 FS 平台） |
| `../models/k1012_m120/` | K1012 m120 诊断资产副本：`v454r2.onnx` f4e580e7…、`policy.onnx` b8258567…、`manifest.json`、`build.py`、`export.json`、`identity.json`、`train_config.json`、`README.md`（原件 `02-训练/权重/K1012_m120_SIM_ONLY/`） |
| `deploy_k1012_m120_20261222/` | **部署包采纳**：`README_交接.md`、`MANIFEST.json`（DRY_RUN_ONLY / hardware false / NOT_CLEARED / sim2sim missing）、`SHA256SUMS.txt`、`evidence/`（x86 build/ctest 2/2/audit HIP sign=1/parity 378×5）、`kit_README.md`、`README-K1012-M120-DEPLOY.md`；`../models/k1012_m120/policy.onnx` f4e580e7 = 包主模型（== v454r2）；`deploy.yaml` 合同与运行时逐项一致（`test_deploy_k1012_contract`） |
| `w2_c2_50/` | **W2.4 C2_50 接入 FSM（替换 soup75 为当前 W2 试测权重，键 b）**：`probe_c2_50.py`/`probe_c2_50_fsm.log`（flat .3→.32、full 1.2→.61、reverse/strafe/turn/zero；lab 1.2 4.7s FS、long 1.2 6.1s FS、wide .6 9.0s FS、stones .6 6.5s FS、flightB 掉、flightC 单次 FS）；`summary.json`/`strict_flat.json`/`lane_summary.json`/`lane_eval.csv`（W2.4 342 行：flat 30/30、strict 8/9 knee_x 未过、gait 11/15、lab 6/6、long 6/6 .6+、wide/stones 6/6、stairs10/20 6/6、flightB 1–2/6 flightC 0–2/6）；`gate_direct_g6.json`、`second_sim_quick.json`（flat/vy/wz/rough/obst 2/2、stairs/down 0/2、rc_climb 4/4）；`matrix_c2_50.csv`；`gates_checked.json`（promotable=false） |
| `p3_cli_smoke_c2_50.log` | C2_50 CLI：flat .3→x 5.75 FS；lab 1.2 4.7s→(2.92,−3.00,1.00) FS；long 1.2 6.1s→(−0.66,−5.03,1.77) FS |
| `w2_soup75/` | **W2.1 soup75 接入 FSM 试测**：`probe_soup75.py`/`probe_soup75_fsm.log`（flat straight .3→.31、full 1.2→.61、reverse/strafe/turn/zero、lab 1.2 4.7s FS、long .6 6.1s FS、wide .6 9.0s FS、flightB/C 掉）；`unified_contract_v1.json`（W2 合同 cmd×[2,2,.25]/leg .25/wheel 10/alpha1/no soft）；`w2_soup_75_eval.csv`（W2.1 90 行：flat 30/30、lab/long 6/6 at .45/.6/1.0/1.2）；`REPORT_W2_1_STAGE.md`、`REPORT_W2_1_DAG2.md`、`REPORT_W2_2_A_TEACHER_CONTRACT_AUDIT.md`、`REPORT_W2_2_B_CRITIC_PRETRAIN.md` |
| `p3_cli_smoke_w2.log` | soup75 CLI：flat .3 3 s→x 5.71 FS；lab 1.2 4.7 s→(2.92,−2.95,1.00) FS；long 1.2 6.1 s→(−0.58,−4.97,1.76) FS |
| `p3_cli_smoke.log`（2026-12-22 午2 更新） | **平地不限速 + 慢速**：v454 flat 默认 full W（cmd 1.20, x 7.62, vx .996）；`--fwd-max 0.8` flat（x 6.94, vx .756）；lab `--slow` 4.3 s→FS；lab `--fwd-max 0.8` 4.1 s→FS；flightC `--slow` 3.3 s→FS；F160 lab；v454_old `--slow` lab |
| `p3_gui_user_gamepad_session_2212.csv` / `.log` | **最新用户手柄 session**（22:12:18–22:14:49，7453 行×37 列，1,461,368 bytes，真实 DualSense；spawn/v454/chase；只动摇杆无按键）：**无 PASSIVE**（states: FLATWALK 6746 / READY 707；upright min .57）；实际爬 **long(z1.81)、lab(1.02)、flightC(0.73)、wide(1.23)**；t=89.76 在 long 下段 −y 边沿 (y=−6.05, −4.05) pad=(0.985,−0.196,0) tilt 37→55°、upright .79→.57 后**自行恢复**（1.2 s 内回到 .987）；结束于 (10.47,−8.53,z.46) cmd=0 park；gui.log 关窗地址块：`===== 仿真 LOG 保存地址（完整路径）=====` → `/home/robot/unified_fsm/logs/gui_20261221_221218.csv` |
| `p3_gui_user_gamepad_session_2200.csv` / `p3_gui_user_gamepad_session_2200.log` / `analyze_user_session.py` | **用户真实手柄实测**（22:00:28–22:03:15，8247 行×37 列，真实 DualSense；全 spawn/v454/chase；只动摇杆无按键）：爬 lab/long/wide 成功；2 次 PASSIVE 都是地形（long 楼梯下段侧边满舵+左横移；y=−7.2 旧低障碍 obs3 满 W 直行）；详见 `../../docs/gamepad-session-20261221-2200-analysis.md` |
| `p3_gui_pad_sim_session_sample.csv` / `p3_gui_pad_sim_session.log` / `p3_gui_pad_sim_vpad.log` | **逐拍手柄+仿真 CSV 回归样本**（虚拟手柄 `pad_sim_new.py`）：1320 行 × 37 列；`pad_connected=1` 825 行；动作 △F160/○stand/Start reset/□v454/PS camera/×stop/○stand；x 0→1.79 m；0 error |
| `p3_gui_user_pad_attempts_2155.log` / `p3_gui_live_session_start.csv` / `p3_gui_unified.log` | 用户 21:55 手柄尝试的**事件级**日志（3 次 v454 stick W → upright<0.53 PASSIVE → reset spawn；当时无逐拍 CSV）；重启后自动逐拍 log 的开头样本；当前 GUI 启动日志 |
| `view_chase_spawn.png` / `view_chase_flat.png` / `view_chase_flat_after_turn.png` / `view_chase_lab_render.png` | 视角证据：GUI 默认 chase（狗头底部中央、镜头在狗后、方位角=狗头 yaw）；flat 起步；XTest 实按 `3`+`W+Q` 转弯后（相机随狗头转、狗头仍底部中央）；lab 离屏渲染 |
| `pad_sim_new.py` | 虚拟手柄（/dev/uinput，需 root）：按新 FSM 映射脚本化 △□○×/Start/PS + 摇杆，用于验证手柄数据与逐拍 CSV（P3 `--gamepad-dev /dev/input/event22 --log-csv logs/test_pad_session.csv`） |
| `probe_chasecam*.py` / `xsend.py` / `decode_xwd.py` | 视角调参（az 约定/投影选参）、XTest 实按按键脚本、XWD 截图解码（P3 无 ImageMagick 时用 numpy+PIL） |
| `../models/v454_r2/` | 交付包原样：`v454r2.onnx` SHA `259d841f…c9ee`、`manifest.json`、`actual_runtime_flags.json`、`README.md`、`build.py`、`smoke.py`、`smoke.csv`、`r1_reference.csv` |

复跑：`cd /home/robot/unified_fsm && export PATH=/home/robot/venvs/mujoco/bin:$PATH && python tests/test_unified_fsm.py`

视角：默认 chase；`c`/`C` 或手柄 `PS` 切换 chase↔free；`--view free` 直接自由视角。

CLI：`./run.sh --headless --lane flat --model v454 --script "FLATWALK:3.0,FACTORY_STAND:1.5" --cmd 1.2,0,0`（v454 flat）；`./run.sh --headless --lane lab --model v454 --script "FLATWALK:4.3,FACTORY_STAND:1.8" --cmd 1.2,0,0`（v454 上 lab → FS）；`./run.sh --headless --lane lab --model f160 --script "F160WALK:4.7,FACTORY_STAND:2.6" --cmd 1.2,0,0`（F160 直连）；`./run.sh --headless --lane stones --model v449 --script "FLATWALK:8.0,FACTORY_STAND:1.5" --cmd 1.2,0,0`（legacy v449 旧石阶）。

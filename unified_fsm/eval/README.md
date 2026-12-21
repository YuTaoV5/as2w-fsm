# eval/ — 新独立 FSM unified_fsm/（v2：F160-native 环境 + 老 FSM 地形 + v449/F160 双合一模型）证据

实现：../unified_fsm.py；说明：../README.md；设计：../../docs/unified-fsm-f160-native-20261221.md。**SIM_ONLY**；无场景自动逻辑。

| 文件 | 内容 |
|---|---|
| 	est_unified_fsm.log | P3 python tests/test_unified_fsm.py：**55 OK / 0 FAIL**（env/合同审计、F160 parity 0、READY/STAND、F160 老地形 lab 0/±10°/wide/wide+10/long/flightB/flightC → 8 站定、F160 flat、v449 flat/零杆保持/反向/横移/转向/沙/泥/旧石阶/lab+wide+long 上梯下坡/flightC 1.0/flightB 0.7、v449↔F160 切换、键/lane/tilt guard、**gamepad 映射（无 R3；△=F160、□=v449、轴/精细、pad 动作序列）**、静态审计、CLI smoke） |
| p3_cli_smoke.log | P3 headless CLI：v449 flat（FLATWALK→FACTORY_STAND）、F160 lab、F160 flightB、v449 stones、v449 lab（12 s 上梯+下坡） |
| p3_gui_unified.log | P3 新 FSM GUI（v2）启动日志：[unified]/[plant]/[models]/[f160]/[keys]/[lane]，0 error |
| probe_oldterrain_both.log | v2 初探：v449 老地形（flat/转向/倒车/横移/零杆/沙/泥/旧石阶/lab/wide/long/flightB→fail at1.2/flightC）+ F160 老地形（lab/wide/long/flightB/flightC/ stones 32cm fail；8-at-top 前） |
| probe_oldterrain_v2.log | F160 8-at-top 扫时（lab 4.5–5.1、wide 8.6–9.4、long 5.9–6.5、flightB/flightC 初扫）+ v449 flightB/flightC 速度扫 + v449 wide/long 正下台阶 PASSIVE（限制） |
| probe_f160_flightB_flat2.log | F160 flightB 起点 x 扫（−10.20 可用 → 改 lane start）+ F160 flat 前向/零杆/反向/转向/横移 |
| probe_flightC_newbase.log | 定基线后 flightC 扫：F160 x0/drive（−10.35 drive 7.6–8.4 可用 → 8.2）；v449 vx（1.0 可用，1.2 卡顶） |
| diag_f160_flightB_old.py / diag_oldterrain_loads*.py / diag_f160_state_diff2.py | 调试：flightB 顺序/时序、轮载、fresh vs reused 状态（warmstart 问题 → reset_lane 清零 warmstart） |
| proto_*.py / probe_*.py / diag_new_fsm_*.py | v1（简化 8-lane 世界）原型与诊断，保留作历史 |

复跑：cd /home/robot/unified_fsm && export PATH=/home/robot/venvs/mujoco/bin: && python tests/test_unified_fsm.py

# HIM-P9500-D01-dag2 — FSM 接入与证据（2026-12-28，SIM_ONLY）

- 模型：`../../models/him_p9500_dag2/`（`policy.onnx`=dag2.onnx SHA `a3d905fe…`；`dag2.pt` `5767051d…`；runtime/manifest）；`../../models/.../README.md` 为合同。
- 源：`02-训练/权重与checkpoint/HIM-P9500-D01-SIM_ONLY-20261228/`、`02-训练/源码/HIM-P9500-D01-20261228/`（本目录复制 README/distill.py/models.py/world.py/verify.py/check_*.py/replay.py/independent.py/launch.sh/LOCK.sha256/runtime/manifest 供复核）。
- 接入：HIM 342→16 与 FSM `W2Pilot` 观测/动作完全一致（exact q0、轮槽0 q−q0、实测轮 dq、leg .25/wheel 10/alpha 1.0/无 cap/soft/无 heading）；**轮限幅 NO-CLAMP ±1000**（同 7000/A500；2000/3500/4000/legacy ±12）；FSM 指令包线满 W→vx .80、vy ±.40、wz ±1.0、z slow→.40。
- `probes_20261228.log`：flat 满 W cmd (.8,0,0)，vx_med .78，up_min .997，z_end .35，dx +2.15 m/3 s；slow cmd .40；strafe (.0,.4,0)；turn (0,0,1.0)。CLI flat 满 W 3 s→FS x 7.16 z .453 up 1.0；lab --slow 8 s→F160WALK z .914→FS z .973 up .979；**wide 满 W 4 s→F160WALK z .791 up .964→FS→PASSIVE（摔）**。
- `test_unified_fsm_93_ok_2_fail.log`：**93 OK / 2 FAIL**（2 为已知 F160 lab+10°/flightB 楼梯，未放宽）；HIM tests：key h/切换、cmd 包线 (.80,.40,1.0)、z slow .40、NO-CLAMP ±1000 与切回 ±12、pilot history/last_a reset、flat 2.5 s、CLI flat/lab smoke；D-pad 6-cycle、HUD label/hint、weight key switch/CLI/clamp list 均已含 HIM。
- `p3_gui_him.log`：P3 GUI 重启 PID **424897**（`--lane lab`，默认 w3l_2000），log `gui_20261228_133712.csv`，banner `[him] ...`/`h=HIM-P9500`，0 error。
- 边界：HIM 的 Isaac 评估数字（上/下楼 32/32 等）来自源 README 的 GPU PhysX 同条件；FSM 是 MuJoCo F160 legacy terrain 的 sim2sim，**只做了上述烟测/测试**，不能当 Isaac 复现或真机放行；wide 满 W 在 FSM 上会摔；HIM 深蹲/冲击/上坡/转向/高速问题见源 README；**SIM_ONLY、非候选、未真机放行**。

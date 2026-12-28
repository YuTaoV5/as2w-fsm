# HIM-P9500-D05 r01 joint01 student_048 — 新 FSM 接入与证据（2026-12-28，HOLD / SIM_ONLY）

- 来源：P3 `/home/robot/as2w-him-p9500-d05-20261228/r01/joint01/student_048.onnx`（用户指定）；SHA **`66fcab56…`**；runtime **`b4a9dc36…`**；PT **`8f971b6e…`**；`policy_id HIM-P9500-D05-joint01-student_048`；`training_contract 41b36f82…`；parent D03 `efef337a…`/`019d7961…`；teacher P9500 `14c0dc22…` 不加载；critic stale；HOLD/SIM_ONLY。
- `actual_runtime_flags` 与 D04 逐项相等（已校验）；HIM342、NO-CLAMP ±1000、满W vx .80、vy±.40、wz±1.0、z slow .40；新增 `models/him_p9500_d05/`（policy.onnx/student_048.onnx/runtime/README）；`x` 键 / `--model him_p9500_d05` / D-pad↑ 第8档；`--policy-him-d05`；默认仍 w3l_2000。
- 训练：D05 = D04 配方 + 下坡转向课程（79 下坡 env，36 转向，−10/-15/-20° 各 12，峰 0.35–1.0 rad/s，停顿/连续反打）；r01 已跑完 64 轮（`P3_END.json`：complete_training true，updates 89600，sim_only/promotable false，END 19:08）；**048 是 round48 中间点**；最终 student_064 在 P3（未加入；高姿态 158/早停 2/平地 80/推扰 37/下坡 68 退化）。
- 证据：`P3_audits_STATUS_20261228.md`（r01 全表）、`P3_round_048.json`、`P3_student_048.json`、`P3_START_SNAPSHOT.md`、`P3_END.json`；源预检 `README.md`/`precheck.json`/`schedule.patch`/`prepare.py`/`FILES.sha256`；本地源 `02-训练/源码/HIM-D05-下坡转向课程-20261228/`。
- 指标（STATUS）：student_048 零速 45.00/前 .8 44.77/倒 .8 44.76 cm，高姿态 **160/160**、早停 **0/160**、跟踪 88/160、平地综合 88/160、短上 95/96、长上 40/48、短下 96/96、长下 48/48、上坡 72/72、**下坡 71/72**、**推扰 40/48**、初倾 24/24；round48 push 40/48。
- `test_unified_fsm_102_ok_2_fail.log`：**102 OK / 2 FAIL**（2 已知 F160 楼梯；D05 2 条报告通过：key x/包线/z slow/NO-CLAMP/pilot reset/j→±12；flat 2.5s up .999 z_med .362 dx 2.08 vx .94；CLI flat→FS x 7.63 z .45、lab --slow→FS z .92 up .96、wide 满 W→FS z .94 up .95；W3 key/clamp/CLI、D-pad 9 循环、HUD 含 D05）。
- FSM 烟测：flat 满 W 3s dx +2.55 vx_med .94 **z_med .362**（偏低，不同于 D04 .453；与 Isaac 高姿态 160/160 有 sim2sim 差异，留观）；lab --slow→FS z .92；wide 满 W→FS z .94 稳（D04 在此摔）。
- P3：code/model/tests 已上传（19:15:57）；**当前 GUI PID 571507（18:26:11 启动）已含 PP5/统一手柄，但不含 D05**（19:17 CSV 活跃，未打断）→ 关窗重启 `./run.sh --lane lab` 后按 `x` / D-pad↑ 第8档。
- 边界：**HOLD / SIM_ONLY / 研究非候选 / 不可真机**；048 中间点，最终 064 未加入；不替换 D04/PP5/032/交付包；D05 长上梯 40/48、平地跟踪 88/160、FSM flat 姿态低；仅烟测+测试，不等同训练矩阵/真机。

> ⚠ **已被 2026-12-21 晚版本取代 / SUPERSEDED**：本文件记录的是当日早先"approach 对正/居中 + 自动接管 + 自动停顶"的 F160 集成实验；用户随后明确**严格禁止**任何非本体可观测的 approach 对正/居中、自动场景识别进入状态机。该自动实现及对应测试已全部删除；现行方案见 `docs/unified-models-key-switch-20261221.md` 与 `eval/unified_models_20261221/`（按键切换「合一模型」：`2`=v449、`v`=F160）。

# eval/f160_stair_20261221/ — v453 F160 在 FSM MuJoCo 的测试与接入证据

方案/结论/风险：`docs/f160-stair-20261221.md`；策略与合同：`policies/f160_v453/`（`PROVENANCE.md`）；实现：`f160_stair.py` + `as2w_fsm.py`（`F160STAIR`）。

| 文件 | 内容 |
|---|---|
| `fsm_f160_test.log` | `tests/test_f160_stair.py`：**22 OK / 0 FAIL**（golden 120 帧误差 0；F160 自动 lab 4/4、wide 2/2、long 2/2；legacy flightB/flightC/stones/flat/--no-f160；manual v；zero_latch） |
| `fsm_stair_assist_f160.log` | `tests/test_stair_assist.py`（F160 默认）：**53 OK / 0 FAIL** |
| `fsm_stair_assist_legacy.log` | `AS2W_F160=0 tests/test_stair_assist.py`：**53 OK / 0 FAIL**（v449 基线保持） |
| `fsm_verify_v441.log` | 默认（含 F160）verify_v441：lab 0.4/0.8/1.0/1.2 → end (2.29,−2.94,1.05) FS zmax 1.06；flat/flightB/flightC 等与基线一致 |
| `fsm_flip_chain.log` | `test_flip_chain.py`：**17 OK + 1 故意 PASSIVE** |
| `fsm_stairs_lane_legacy.log` | v449 专项（隔离 F160）：28 CLIMBED / 2 FAIL（`v=0.48 vy=−0.06 wz=−0.30` 两条斜向+转向上楼已知案例） |
| `fsm_entry_v449_legacy.log` | v449 入口诊断（隔离 F160）：lab 入口 CLIMBED 记录；flightB on-steps 记录 |
| `probe_f160_fsm.log` | 原始 F160 直驱 FSM 世界（无 FSM 状态）：lab 6/6、flightB 3/3、flightC 0/2、wide 3/3、long 3/3；速度扫 lab 4/4、long 4/4 |
| `probe_f160_extra.log` | 短起步/角度/偏置：lab 短起步 4/4、lab x0=0.55/0.75 yaw±10 3/4；flightB yaw±10 0/2；wide yaw±10/±20 4/4；long yaw±10 2/2、yaw±20 0/2 |
| `p3_gui_f160.log` | P3 GUI 最终启动日志（scene flat/as2w_scene.xml、`v=F160上楼`、`[f160]` 状态、0 error） |

复跑见 `docs/f160-stair-20261221.md` §6。**SIM_ONLY**：未上真机；jam_brake 未复现；速度不跟踪（实际 0.53–0.79 m/s @ cmd 0.32）；flightB 留 v449（F160 不稳）；flightC/石阶留 v449（OOD）。

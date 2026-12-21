# eval/unified_models_20261221/ — 无场景自动逻辑 + 按键切换「合一模型」证据（2026-12-21 晚）

方案/结论/风险：`docs/unified-models-key-switch-20261221.md`；实现：`as2w_fsm.py`（`F160Walk`，`2`=v449 合一模型 / `v`=F160 合一模型）；策略合同：`policies/f160_v453/`。
**与被取代的 `eval/f160_stair_20261221/` 不同：本目录对应已删除全部 approach 对正/居中/自动识别/自动接管/自动停顶的版本。**

| 文件 | 内容 |
|---|---|
| `unified_model_test.log` | `tests/test_unified_models.py`：**21 OK / 0 FAIL**（golden 120 帧误差 0；静态审计 forbidden/geo 全空；F160 键 v+W→8 停顶 lab 3/3、wide 2/2、long 2/2、flightB 1/1；F160→v449、v449→F160；F160 平地前向/零杆前移/无倒车转向横移；v449 原始楼梯 lab/wide/long/flightB；`--no-f160`） |
| `probe_f160_manual.log` | F160 直驱 FSM 世界（无 FSM 状态）：平地零杆/前向/倒车/横移/转向；梯段 vx 扫（lab/wide/long/flightB/flightC）；到顶零杆仍前移；yaw 偏置（lab ±10 可、±20 掉；wide/long ±10 可） |
| `probe_handover.log` | v449 原始（无辅助）楼梯；v449 零杆刹停；F160→FS 在顶（blend 0/1/3 均稳）；F160→v449 零杆；v449→F160 行走中 |
| `diag_f160_flightC.log` | F160 flightC 起点敏感：直接 −10.8/−10.5/−10.35/−10.2/−9.9 可上，−10.65/−10.0 掉；pre-FS 25 步 3/3 可上；FSM 键控 −10.35/−10.2 掉、−10.65/−10.5 7.2 s 未到顶 → **flightC 不作为可靠支持项** |
| `fsm_verify_v441_raw.log` | 默认（无辅助）`verify_v441`：flat 行不变；lab 原始 0.4 卡住 0.76 / 0.8 到 1.24 z0.59 / 1.0 摔 GETUP / 1.2 到 10.96；flightB/C 原始行 |
| `fsm_verify_y22.log` | `verify_y22`：30 PASS / 0 fail（y22/y21 自带图内模式，非场景状态机） |
| `fsm_verify_v398_raw.log` | `verify_v398` 诊断（无 PASS/FAIL 汇总）：flat/阶梯/石阶原始行 |
| `fsm_flip_chain.log` | `test_flip_chain.py`：17 OK + 1 故意 PASSIVE |
| `p3_gui_f160.log` | P3 GUI 最终日志（scene flat/as2w_scene.xml；2=合一模型v449 / v=合一模型F160；`[f160] ... enabled=True`；0 error） |

**SIM_ONLY**；无自动对正/居中/识别/停顶；F160 只能前推直行/上楼（零杆前移 ~0.47 m/s、无倒车/转向/横移）；flightC 不稳定；`jam_brake` 未实现；速度不跟踪；未上真机。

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

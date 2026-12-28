# 新 FSM 集成老 as2w_fsm 的 AnyMotion + 合一模型（legacy AS2-W 模式；2026-12-28）

用户要求：把 `as2w_fsm` 里的 **AnyMotion 能力**和**合一模型**也集成到新 FSM。本次在不破坏新 FSM 正常 F160-native 行走/V12 起身/HUD 的前提下，在新 FSM 入口增加 **legacy AS2-W 模式**，由老 FSM 引擎运行 AnyMotion（104 动作）与老 **v449/F160 合一模型**。

## 为什么是 legacy 模式（不是塞进 F160-native 窗口）

- AnyMotion `release_v010`（官方 AS2-W 训练/评估合同）与老 FSM 的 live 适配 **必须在老 AS2-W 1.25 ms Euler+pyramidal 力矩 plant** 上运行：`anymotion_fsm.py::LiveMotion` 会断言 `torque`、`decim`、`pmsm_clip`、旧执行器/触点/摩擦等；它已在该 plant 上做了 live 复验（yaw0 99/104 strict，六 yaw 589/624 等；见 `eval/anymotion_live_20261227/`）。
- 新 FSM 正常模式是 **F160-native plant**（27.5 kg、5 ms implicitfast/elliptic、位置执行器、armature/frictionloss）——把 AnyMotion 硬套上去不是老 FSM 的已验证行为，结果不可信；也不应在正常模式里偷偷换物理。
- 因此：**新 FSM 正常模式完全不变**；另加 legacy 入口，直接使用老 `as2w_fsm` 的 plant/唯一起身/AnyMotion（与老 FSM 窗口完全一致的行为与已验证结果）。老 FSM 的 AnyMotion 改动/资产（`as2w_fsm.py`, `anymotion_fsm.py`, `anymotion_pad.py`, `tools/anymotion_core.py`, `assets/anymotion/{release_v010.onnx,release_v010.json,reference_v010.sha256,LICENSE.AnyMotion}` 等）也随本次一起提交，新 FSM 入口引用同仓库/同机的老 FSM。

## 新 FSM 新增入口（`unified_fsm.py` / `run.sh`；剩余参数转发给老 FSM）

```bash
cd /home/robot/unified_fsm          # 或本地 repo/unified_fsm
./run.sh --legacy-as2w              # 老 AS2-W 窗口：v449/F160 合一模型 + AnyMotion 菜单（在同一个老 FSM 里）
./run.sh --anymotion-menu           # 同窗口，直接做 AnyMotion 浏览/播放（Y+编号+Enter / 手柄）
./run.sh --anymotion 100,94,82      # 无窗口连续播放（老 FSM --anymotion；默认推荐 100,94,82）
./run.sh --list-anymotion           # 列出 104 个动作编号
```

- 自动定位老 FSM：`AS2W_LEGACY_DIR` 环境变量 → `unified_fsm/..`（本地 repo 根 `as2w_fsm.py`）→ `/home/robot/as2w_fsm`；可用 `AS2W_LEGACY_DIR=/path/to/as2w_fsm` 显式指定。
- 老 FSM 的窗口/键盘/手柄能力保持原样：**`2` = v449 合一模型，`v` / `R3` = F160 合一模型**（F160 上楼/直行；`8` 站定），`W/S/A/D/Q/E` 摇杆、`1`=起身（老 S8）、`0`=PASSIVE、`R`=重置、`Y`+编号+`Enter`=AnyMotion、`R2`+`□100 △82 ○70 L1 103 R1 94`、**DualSense 先按住 R2 + 方向键左右选动作/上下换类别 + L2 确认（或 R3 确认）；单按 R3 仍切 F160**；`L3` 预览等（详见老 FSM README 与 `eval/dualsense_l2_20261228/README.md`）。
- AnyMotion 可从 **FACTORY_STAND** 或 **v449 FLATWALK** 请求（老 FSM 行为）：行走中请求会先刹停→站定→播放→回 `FACTORY_STAND`；F160WALK 中不允许请求（先 `8` 站定或 `2` 切 v449）。
- 老 FSM 的 AnyMotion 104 动作（Q/H/F 姿态；pitch/twist/roll/jump/transition）与长程位置累积、`#100 Q2Q_jump`、`#94 H2Q`、`#82 Q2H` 等；无 T/L 复位；仅显式 `R`/Start。
- 新 FSM 正常的 `--model w3l_2000/...`、V12 起身、HUD、权重循环等**都不受 legacy 模式影响**。

## 复验（P3；SIM_ONLY）

- `unified_fsm/tests/test_unified_fsm.py` 新增 `test_legacy_as2w_wrapper`：
  - `--list-anymotion` → 104 行 + `Q2Q_jump`/`F2F_back360`，rc0；
  - `--anymotion 100` → `[AnyMotion] Q2Q_jump -> FACTORY_STAND pass=True`，rc0；
  - `--legacy-as2w --headless --no-gamepad --script "FLATWALK:2.0,FACTORY_STAND:0.5"` → `v449-L28-D6` → FS，rc0；
  - `... "F160WALK:2.0,FACTORY_STAND:0.5"` → `v453-F160` → FS，rc0。
- 综合测试 **95 OK / 2 FAIL**（`eval/legacy_anymotion/test_unified_fsm_95_ok_2_fail.log`；2 FAIL 仍为原有 F160 lab+10°/flightB 楼梯，未放宽）。
- 窗口 dispatch 在 Xvfb 下烟测（`eval/legacy_anymotion/new_legacy_viewer.log`、`new_am_menu.log`）：`--legacy-as2w` / `--anymotion-menu` 均启动老 FSM 窗口（AnyMotion Y/R2 提示、v449/F160 键位），20 s 后由 timeout 结束（无 Traceback）。
- 示例日志：`eval/legacy_anymotion/{new_list_am.log,new_am100.log,new_legacy_v449.log,new_legacy_f160.log}`。
- P3 当前新 FSM GUI（HIM 测试）PID 424897 保持运行，未重启；legacy 模式在单独终端/窗口按上述命令进入。老 FSM P3 `/home/robot/as2w_fsm` 已有 AnyMotion 资产（release_v010.onnx 31 MB、104 reference、anymotion_fsm/pad 等）。

## 边界

- **SIM_ONLY**；AnyMotion / 老 FSM 的 S8 起身 / v449/F160 均未真机放行；新 FSM 正常模式的 V12、HIM-P9500 等同样 SIM_ONLY/未真机放行。
- legacy 模式沿用老 FSM 的旧物理/旧 S8 起身/旧输入映射（R3=F160、L2 慢速、R2+方向+L2 AnyMotion）；**不要**把新 FSM 的 D-pad↑ 权重循环/`h`/V12 等键位当作旧 FSM 键位。
- AnyMotion 104 个动作是固定高动态技能段（1–4 s），不是连续行走/遥控；失败/中断会按老 FSM 逻辑回站/保护；选择前先看老 FSM `assets/anymotion/README.md` 与 `eval/anymotion_live_20261227/README.md`。
- 新 FSM 的 `v449`/`f160` 模型（F160-native plant）与旧 FSM 的同名 v449/F160（老 plant）是**两套不同物理**；legacy 窗口里的是旧 FSM 版本（本次“合一模型”），正常窗口里的仍是新 FSM 的 F160-native 版本。

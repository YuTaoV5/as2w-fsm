# 统一遥控手柄按键配置（DualSense；2026-12-28）— 解决新 FSM / legacy AnyMotion 冲突

## 当前冲突（已定位）

1. **新 FSM 正常窗口以前不读取 R2**：按旧 AnyMotion 的 `R2+←/→` 会被当成 D-pad 直接 **改 lane**；`R2+↑` 会被当成 **切权重**；`R2+L2` 会变成 fine；`R2+□/△/○/L1/R1` 会触发 v454 / F160 / 站定 / lane。→ 想用 R2 层时，新窗口反而误操作。
2. **两窗口同键不同义**：新窗口 `△=F160`、`R3` 不用、`PS=视角`、`L1/R1/D-pad`=lane/权重；旧 legacy 窗口 `R3=F160`、`△=getup(S8)`、`PS=stop`、`L1/R1`=侧空翻/后空翻、D-pad=jump/sit/twist/shake。→ 在 legacy 窗口按新 FSM 习惯的 `L1/R1` 会做空翻、按 D-pad↑ 会跳。
3. **新 FSM 没有 getup 手柄键**，旧 FSM `△=getup` 无法沿用。

## 统一方案：基础层 + R2 AnyMotion 层

**原则**：两窗口共享键含义对齐；**R2 是唯一的 AnyMotion 层**（legacy 生效；新窗口为安全锁定）；legacy 窗口由新 FSM 自动加旧 FSM `--unified-pad`，把旧 D-pad/L1/R1 基础动作禁掉，但 **R2 层保持不变**；旧 FSM 单独启动（不带 `--unified-pad`）仍保留原映射（空翻/D-pad 小动作）。

### 基础层（不按 R2）

| 按键 | 新 FSM 正常窗口（F160-native） | legacy AS2-W 窗口（`--legacy-as2w` / `--anymotion-menu`，自动 `--unified-pad`） |
|---|---|---|
| 左摇杆 | vx +1.2/−0.8 / vy ±0.4 | 同 |
| 右摇杆 | wz ±0.8 | 同 |
| L2（单独） | 精细 ×0.4 | 同 |
| □ square | 平地合一 **v454** | 平地合一 **v449**（同角色，引擎不同） |
| △ triangle | **getup（V12；READY/PASSIVE/FACTORY_STAND；行走中忽略）** | **getup（老 S8；旧 FSM 规则）** |
| R3 | **F160 合一**（切换；F160WALK 中 → 站定） | **F160 合一**（`f160walk`，同旧 FSM） |
| L1 / R1 | 上一 / 下一 lane | **无动作**（旧侧空翻/后空翻在此模式禁用；旧 FSM 单独启动仍可用） |
| D-pad ↑ | 权重 7 档循环 `2000→3500→4000→7000→A500→HIM-D01→HIM-D04-032→2000` | **无动作**（R2+↑ = AnyMotion 上一家族） |
| D-pad ← / → | 上一 / 下一 lane | **无动作**（R2+←/→ = AnyMotion 上/下一动作） |
| D-pad ↓ | spawn lane | **无动作**（R2+↓ = 下一家族） |
| ○ circle | FACTORY_STAND | 同 |
| × cross | 松杆 zero（不是刹车；停车用 ○ 或 Select） | 同（stop） |
| **PS** | **stop**（原相机移到 L3） | **stop**（与旧 FSM 一致） |
| **L3** | **切换视角 camera** | 单按无（R2+L3 = AnyMotion 预览） |
| Select | PASSIVE | 同 |
| Start | 重置当前 lane（READY） | 重置（旧 FSM reset） |

### R2 层（AnyMotion；legacy 生效；新 FSM 正常窗口 = 安全锁定）

| 组合 | legacy AS2-W 窗口（`--legacy-as2w` / `--anymotion-menu`） | 新 FSM 正常窗口 |
|---|---|---|
| **单按 R2 / 按住 R2** | 进入 AnyMotion 组合层（R2 自身不动作） | **安全锁定**：松杆；忽略所有 D-pad/按键；L2 不 fine；不改 lane/权重/模型；打印一次提示 |
| R2 + D-pad ← / → | 上一 / 下一 AnyMotion 动作（可长按重复） | 被忽略（不改 lane） |
| R2 + D-pad ↑ / ↓ | 上一 / 下一家族（family） | 被忽略（不改权重/spawn） |
| R2 + L2（**先按住 R2，再新扣下 L2**） | **播放当前选中** | 被忽略；且 R2 按住时 L2 不 fine |
| R2 + R3 | **播放当前选中**（`am_play`） | 被忽略（不切 F160） |
| R2 + L3 | 预览当前选中 | 被忽略（不切视角） |
| R2 + □ / △ / ○ / L1 / R1 | 直选 **#100 / #82 / #70 / #103 / #94** 并准备/播放 | 被忽略（不切模型/不 getup/不站定/不 lane） |
| R2 + × / Select / Start / PS | stop / PASSIVE / reset / stop（非 AnyMotion；整包语义） | 被忽略（安全锁定） |

- **L2 单独 = 精细 ×0.4**；AnyMotion 确认必须 **先按住 R2 再新扣 L2**（或 R2+R3）；松开 L2 后才能再次确认。
- 无 R3 手柄：新 FSM 可用键盘 `v`（F160）/`u`（getup）作为回退；DualSense 有 R3。旧 FSM 独立启动 `--unified-pad` 不自动加，可显式传。
- 旧 FSM 的侧空翻/后空翻/跳跃/坐/扭/摇 **只在 `./run.sh --legacy-pad`（或直接 `Gamepad()` 默认旧映射/键盘）** 保留；默认 `./run.sh` 与通过新 FSM legacy 入口（自动 `--unified-pad`）时手柄上不再误触。

## 已实现

- 新 FSM `unified_fsm/gamepad.py`：**SYN_REPORT 整包解码**（R2 与按键同包无顺序竞态）；R2 按住 → **安全锁定**（松杆、忽略全部 D-pad/按键、L2 不 fine）；新增 `△=getup`、`R3=F160`、`L3=camera`、`PS=stop`；`D-pad/lane/权重` 不变。
- 新 FSM `unified_fsm.py`：`handle_pad_action("getup")`（仅 READY/PASSIVE/FACTORY_STAND；行走中忽略；READY upright 按 V12 特判直接 FS）；banner/HUD 更新；legacy wrapper 自动给老 FSM 加 `--unified-pad`。
- 旧 FSM `as2w_fsm.py`：`Gamepad(..., unified_pad=False)`；`--unified-pad`：基础 D-pad / L1/R1 禁用；**R2 层（AM_HAT/AM_BUTTON）完全保留**；`R3=F160, △=getup, □=v449, ○=stand, ×/PS=stop`；旧 FSM 独立启动默认不变。
- 文档/测试/证据：`unified_fsm/eval/gamepad_unified_20261228/`、`tests/test_unified_fsm.py::test_gamepad`、`../tests/test_gamepad_unit.py`。

## 复验（P3；SIM_ONLY）

- 新 FSM 综合 **98 OK / 2 FAIL**（2 FAIL 仍为原有 F160 lab+10°/flightB 楼梯；新增 R2 safe-lock 报告并更新 mapping/static/pad actions：△getup READY→FS OK）。`eval/gamepad_unified_20261228/test_unified_fsm_98_ok_2_fail.log`。
- 旧 FSM `tests/test_gamepad_unit.py`：`ALL GAMEPAD LOGIC TESTS PASSED` + `UNIFIED PAD GUEST LOGIC PASSED`（R2+←/→→am_family_prev/am_next；R2+L1→AM/103；R2+R3→am_play；R3→f160walk；基础 L1/D-pad 禁用；默认旧映射 L1→sideflip 保留）。`old_test_gamepad_unit.log`。
- legacy wrapper：`--legacy-as2w --headless` 自动带 `--unified-pad`，v449 FLATWALK→FS 通过；Xvfb `--legacy-as2w --no-gamepad` 启动老窗口 OK。`legacy_unified_pad_headless.log` / `legacy_unified_pad_xvfb.log`。
- **默认 `run.sh`（2026-12-28 追加）**：
  - **老 FSM `./run.sh` 默认 = 统一手柄层**（`as2w_fsm.py` 的 `--unified-pad` 默认 ON，`./run.sh` 无需任何参数）；`./run.sh --legacy-pad` 才恢复旧映射（D-pad jump/sit/twist/shake + L1/R1 侧空翻/后空翻；R2 AnyMotion 层不变）。Xvfb 验证：`./run.sh` 打印 `[pad] --unified-pad ...`；`./run.sh --legacy-pad` 不打印且保留旧映射。老 FSM `tests/test_gamepad_unit.py` 仍 `ALL PASS + UNIFIED PAD GUEST LOGIC PASSED`。
  - **新 FSM `./run.sh` 默认就是统一手柄层**（`gamepad.py` 无条件启用 R2 安全锁定/R3=F160/△=getup/PS=stop/L3=相机），无需额外参数；默认权重/默认 lane 未改（仍 `w3l_2000` / `spawn`；D04 用 `y` 或 `--model him_p9500_d04`）。
  - 新 FSM legacy 入口 `--legacy-as2w` / `--anymotion-menu` 仍自动传 `--unified-pad`（现在也是老 FSM 默认；显式传 `--legacy-pad` 可恢复旧空翻/D-pad）。
- **P3 当前 GUI PID 540523（17:27:33 启动）已加载统一手柄层**（`gamepad.py` mtime 17:09:16 < 启动；17:30 CSV `gui_20261228_172735.csv` 活跃）；上一进程 519139 已退出。旧 FSM `/home/robot/as2w_fsm/as2w_fsm.py` 已更新（默认 unified-pad；`--legacy-pad` 可回退；`./run.sh` 默认即统一层）。

## 边界

- **SIM_ONLY**；不涉及真机/DDS/LowCmd；AnyMotion/老 S8/老 v449/F160 仍未真机放行；新 FSM 的 D04 仍 HOLD/暂不建议真机。
- 新 FSM 正常窗口不能播 AnyMotion（F160-native plant 不同）；AnyMotion 请用 `--anymotion-menu` / `--legacy-as2w` legacy 窗口；R2 在新窗口被设计为安全锁定/提示，不会偷偷改状态。
- 旧 FSM 独立启动（不带 `--unified-pad`）仍保留旧手柄空翻/D-pad 小动作；不要把它和新 FSM legacy 入口混为一谈。

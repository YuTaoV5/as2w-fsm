# 一个新 FSM 会话兼顾：权重切换 + AnyMotion + 视角切换/跟随（2026-12-28）

用户：需要一个 FSM 兼顾切换权重、兼顾 AnyMotion、能够做视角切换和跟随。

## 结论（先看这里）

- **默认 `./run.sh` 的新 FSM 保持同一个会话/进程/窗口**，现在同时具备：
  1. **权重切换**：D-pad↑ 九档 / `j k l i p h y x t` / CLI `--model …`（w3l_2000 默认、W3 系、A500、HIM D01/D04/D05、PP5）——原样，按 `F`/`R2+R3` 进 AnyMotion **不会丢当前权重/位姿/lane/相机**。
  2. **AnyMotion**：`F` 或手柄 `R2+R3` → 新 FSM **暂停但保留状态**（游戏手柄/键盘暂停读取）→ 打开老 AS2-W AnyMotion 子窗口（官方 1.25ms 力矩 plant；`Y+1..104+Enter` / 手柄 R2+←/→ 选动作、↑/↓ 家族、R2+L2 或 R2+R3 播放、R2+L3 预览、R2+□100 △82 ○70 L1 103 R1 94 直选；完整文字提示）→ **关闭 AnyMotion 子窗口 → 新 FSM 原地恢复**（权重、位姿、lane、相机模式全部保留，无 reset）。
  3. **视角切换和跟随**：新 FSM 窗口 `C` 或手柄 `L3` 切 **chase（跟随朝向，第三人称）↔ free（鼠标自由视角，lookat 仍跟随机器人）**；**老 AnyMotion 子窗口新增** `x` 或手柄 `L3` 循环 **follow（原 az=315 固定方位第三人称跟随，默认）→ chase（跟随机器人朝向）→ free（鼠标自由 + lookat 跟随）**；所有模式 lookat 始终跟随机器人。
- 为什么 AnyMotion 仍是老 AS2-W 子窗口而非新 FSM 同一 F160-native 窗口：AnyMotion v010 `LiveMotion` 只验证/断言老 1.25ms Euler+pyramidal 力矩 plant；新 FSM 正常窗口是 F160-native（5ms implicitfast/elliptic、位置执行器）。硬合并会改变物理且无验收依据。因此采用 **同进程暂停→老 plant 子窗口→恢复**：一次只一个活动窗口/一个手柄读取者；新 FSM 状态保留。**不能**在 AnyMotion 子窗口里切新 F160-native 权重（物理不同）；老窗口里仍可切它自己的 v449/F160（`2` / `v`/`R3`）。
- 两个窗口会同时存在：新 FSM 窗口冻结在后面，老 AnyMotion 窗口在前台；关闭 AnyMotion 窗口后回到被冻结的新 FSM 原状态。

## 操作表

| 场景 | 按键 / 手柄 | 作用 |
|---|---|---|
| 新 FSM 窗口 | D-pad↑ / 键盘 `j k l i p h y x t` | 权重九档切换（默认 w3l_2000；D04 `y`；D05 `x`；PP5 `t`） |
| 新 FSM 窗口 | `C` / 手柄 **L3** | 视角 `chase ↔ free`（chase 跟随机器人朝向；free 鼠标环绕 + lookat 跟随；PS=stop） |
| 新 FSM 窗口 | **`F`** / 手柄 **`R2+R3`** | 暂停新 FSM → 老 AS2-W AnyMotion 子窗口（保留权重/位姿/相机）；R2 单独/R2+其他仍安全锁定 |
| AnyMotion 子窗口 | `Y`+编号+`Enter` / 手柄按住 **R2**：←/→ 选动作、↑/↓ 家族、`L2`（先 R2 再新扣）或 `R3` 播放、`L3` 预览、`□100 △82 ○70 L1 103 R1 94` 直选 | AnyMotion 104 动作 + 原版文字提示（`[AnyMotion] Y + 1..104 + Enter …`、`Hold R2…`、picker `#100 … [family]`） |
| AnyMotion 子窗口 | **`x`** / 手柄 **`L3`**（单按；`R2+L3` 仍是预览） | 相机循环 **follow → chase → free**（都跟随机器人位置；chase 跟随朝向） |
| AnyMotion 子窗口 | `2` / `v` 或 `R3` | 老合一模型 v449 / F160（老 plant） |
| 关闭 AnyMotion 窗口 | 点 X / 正常退出 | 新 FSM 原地恢复（权重/位姿/lane/相机保留） |
| 直达方式（保留） | `./run.sh --anymotion-menu`、`--legacy-as2w`、`--anymotion 100,94,82`、`--list-anymotion` | 直接老 FSM 子窗口/无窗口回放 |

- 新 FSM 相机：`chase` 默认（狗头底部中央/前向 lookat，az=robot yaw，dist 3.2，elev −27）；`free` 鼠标拖拽/滚轮，lookat 跟随机器人。老 AnyMotion 相机默认 `follow`（旧 az=315、elev −18、dist 3.2 位置跟随），`x/L3` 可切 `chase`（az=robot yaw，−27°/−3.2）或 `free`（鼠标；lookat 跟随）；`x` 在 **老窗口**有效（老 `c` 仍是力矩配色；新 FSM 的 `C` 是相机，`x` 是 D05 权重）。
- 切换时新 FSM 的 tick 暂停（sim 时间不走），AnyMotion 用老 plant 独立计时；回新 FSM 后从暂停点继续，权重/姿态/相机/当前 lane 保留。原 sentinel+exit42+run.sh 循环保留为找不到老 FSM 等兜底（正常路径不触发）。

## 实现

- `unified_fsm.py`：F / R2+R3 现在 **不退出**：`vstate["paused"]=True` → `gp.pause()` → `subprocess.run(bash old/run.sh --unified-pad)` → Finally `gp.resume(); gp.take_actions()` 清 stale → `vstate["paused"]=False` → `continue`（同进程/同状态恢复）；`key_cb`/`stdin_loop`/`command` 在 paused 时忽略/不读；`_find_legacy_as2w_dir()` 复用；原 exit42/marker 兜底保留。
- `gamepad.py`：新增 `pause()`（清 actions/axes/r2/hat + drain evdev）与 `resume()`（drain 暂停期间事件 + 清 stale，恢复读取）；`command()`/`take_actions()` paused 时无效；R2+R3→`anymotion` 不变。
- `as2w_fsm.py`（老窗口相机，**新 FSM legacy 子窗口/老 FSM 都生效**）：`cam_state` + `toggle_cam()`；`x` 键 / 手柄 `L3`（single press；`BTN_ACTION["l3"]="camera"`，R2+L3 仍走 `AM_BUTTON` 预览）循环 `follow/chase/free`；相机每拍按模式设置 az/elev/dist/lookat；`follow` 保持旧 az315/ elev−18/ dist3.2 + lookat 机器人；`chase` az=机器人 yaw（0.25s 平滑）/−27°/−3.2/lookat 机器人+0.15；`free` 不碰 az/elev/dist、lookat 跟随；终端 `[view] 默认相机 follow…`、`[view] camera -> …`；`[keys]` / `[pad]` 提示含 `x`/`L3=视角`。
- 文档/测试：`tests/test_unified_fsm.py` 更新 `test_anymotion_inline_entry`（pause/child/resume + old camera static）、`test_gamepad`（R2+R3、R2+其他抑制）、`test_hud_overlay`（ANYMOTION 5 行）；`tests/test_gamepad_unit.py` 老 FSM 映射仍过（新增 L3 camera 不改 R2 层）。

## 复验（P3；SIM_ONLY）

- 综合测试 **103 OK / 2 FAIL**（2 FAIL 仍为原有 F160 lab+10°/flightB 楼梯；`test_anymotion_inline_entry` OK：`old=/home/robot/as2w_fsm cam=True`；run.sh/py/gamepad/hud 均 True）。`eval/anymotion_camera_20261228/test_unified_fsm_103_ok_2_fail.log`。
- **老 AnyMotion 窗口相机**（Xvfb+pty 发 `x` 3 次）：日志 `[view] camera -> chase` → `-> free` → `-> follow`（`old_fsm_camera_x_toggle.log`）。
- **新 FSM 默认 `./run.sh` 全链路**（Xvfb+pty：7s 发 `f`，随后在 AnyMotion 子窗口发 `x` 3 次）：新 FSM `[anymotion] F →` → `[anymotion] 暂停新 FSM（保留当前权重/位姿/相机）→ 老 AS2-W AnyMotion 窗口` → 老 FSM `[run] 启动 as2w_fsm.py --unified-pad`、`[AnyMotion] Y + 1..104 + Enter …`、`[view] 默认相机 follow…` → `[view] camera -> chase` → `-> free` → `-> follow`（`new_F_anymotion_camera_x.log`）。
- **恢复**（另测：F 进 AnyMotion 后，终止老 FSM 子进程模拟关窗）：新 FSM 日志 `[anymotion] AnyMotion 窗口关闭 → 恢复新 FSM（权重/位姿/相机保留）`，同进程继续运行/随后正常处理终止（`new_resume_after_anymotion_close.log`）。未在真实显示器人工点 X 走完整来回；子进程退出路径与点 X 相同。
- 上一提交的 `test_unified_fsm_103_ok_2_fail.log`（exit42 版）保留在 `eval/anymotion_inline_20261228/` 历史；本提交为 pause/resume+camera 最终版。
- P3 当前 GUI **PID 609504（19:57:31 启动）** 晚于本次代码上传（新 FSM 19:54:22、老 FSM 19:55:45）→ **已加载全部新功能**（权重/AnyMotion 暂停恢复/新老相机 L3）；19:59 仍活跃。当前无需重启即可测试：新窗口按 `F`/`R2+R3` 进 AnyMotion；新窗口 `C`/`L3` 切 chase/free；AnyMotion 窗口 `x`/`L3` 切 follow/chase/free。

## 边界

- **SIM_ONLY**；AnyMotion/老 FSM/老 v449/F160 未真机放行；新 FSM 权重（D04/D05/PP5 等）仍 HOLD/研究，不替换交付包。
- “一个 FSM” = **一个默认入口 + 同一个新 FSM 会话/进程/状态**；AnyMotion 必须跑老 1.25ms 力矩 plant，所以表现为前台老 AS2-W 子窗口（新 FSM 冻结在后面，两个窗口短暂同时存在），关闭子窗口回原状态。若要求“同一窗口/同一 plant 同时跑 AnyMotion 与新 F160-native 权重”，物理与验收依据不允许，本方案不做假合并。
- 相机：新 FSM `chase/free`；AnyMotion 窗口 `follow/chase/free`；`free` 用鼠标拖拽/滚轮；`chase` 朝向平滑 0.25s；老窗口 `R2+L3` 仍是 AnyMotion 预览，不是相机。

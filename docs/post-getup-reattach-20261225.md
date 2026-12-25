# 自动起身之后重新接入权重（post-getup weight re-attach）— 2026-12-25

基线：另一个 agent 的 `proprio_r1`（P3 candidate `c49887a0…`；默认 W3L_2000；无航向保持；无图外接触软限位；旧综合测试 86 OK / 2 FAIL，2 项为已知 F160 楼梯回归）。
本增量（`proprio_r1+post_getup_reattach`）：**自动起身完成后，把摔倒前的行走权重重新接入**，无需 R/lane 重置，策略历史/EMA/last_action 清空后继续用同一权重受控行走。

## 行为

- 只在 **guard 摔倒（自动起身 `guard settled`）** 且摔倒前处于行走态（`F160WALK`/`FLATWALK`）时记录 `resume_model`。
- 自动起身成功（HOLD 2.0 s → `_enter_stand("S8 HOLD stable")`）→ `FACTORY_STAND`，**arm weight re-attach**（打印 `[getup] auto weight re-attach armed: <model>`）。
- 在 `FACTORY_STAND` 中：
  - **非 F160 模型**（w3l_2000 / w3l_3500 / W2 / v454 / v454_old / v449）：`FACTORY_STAND` 稳定 **15 ticks（0.30 s）** 后自动重新进入原行走模型；若操作者已经在推摇杆（任一轴 |stick|>0.05），则第一拍立即响应。实测这些模型零杆安全（2 s 位移：w3l_2000 −.002 m、w3l_3500 −.005 m、ctrl_200/c2_50/soup75 <1 mm、v454/v449 +.003/+.008 m）。
  - **F160 直连**：零杆会前移 ~0.47 m/s（实测 2 s +0.887 m），所以 **不在零杆自动进入**；停在 `FACTORY_STAND` 等操作者给前进摇杆（`stick[0]>0.02`）后再唤醒 `F160WALK`（`settle=30` 照旧）。
  - 在 `FACTORY_STAND` 的 re-attach 窗口里，按现有模型键 **`j/k/2/b/m/n/v`** 会直接切到所选权重并进入行走（打印 `operator-selected weight`）；按 **`0`/Select** 取消（回 PASSIVE，不自动重试，`auto_used` 仍为 True）。
  - 自动重接会调用对应 `_enter_walk`：**清空 pilot 历史/EMA/last_action**（`W2Pilot.reset` / `V449Pilot.reset` / `F160DirectPilot.reset`），不重置 lane/位姿（不清 world/位置），不调用 `reset_lane`。
- **不改变**：手动 `u`/`8` 起身不会 arm 自动重接（该行为只针对自动起身）；普通 `FACTORY_STAND`（按 8/○ 或手动起身）仍保持"先 R/lane 回 READY 才能走"；`0` 取消自动；每次 reset 至多一次自动起身（`auto_used` 不复位）。
- 自动起身失败/STOP → PASSIVE：不 arm。`R`/lane 重置清空 `resume_model`。
- 0.3 s FS 窗口内操作者若按模型键，权重切换立即生效；若未按，则按原权重自动重接。

## 代码

- `unified_fsm.py`：常量 `POST_GETUP_RESUME_TICKS = 15`；状态 `resume_model` / `getup_auto` / `resume_after_getup` / `resume_ready_ticks`；`_enter_passive` 记录摔倒前行走权重；`_enter_getup` 标记 `getup_auto=(why=="guard settled")`；`_enter_stand("S8 HOLD stable")` arm；`step` 的 FACTORY_STAND 分支 15-tick/stick 唤醒；`_enter_walk(..., allow_stand=False)` 在 `resume_after_getup` 时允许从 FACTORY_STAND 进入并清 pilot 状态；日志行 `[getup] auto weight re-attach armed` / `weight re-attached after auto getup`；`telemetry.policy_id` = `<model>@proprio_r1+post_getup_reattach`。
- **基线保留**：采用另一个 agent 交付并记录的 `proprio_r1`（P3 `/home/robot/fsm_proprio_r1/candidate`，86 OK/2 FAIL）。本地工作区里未写入其 README/eval 的 `proprio_r2_wheel_free` 试改（`wheel_ctrlrange=None` + 关 wheel ctrl limit）会让 5 项旧测试回归（v454 flat 速度 1.13、v449 stones、C2/ctrl_200 stones 等），未纳入本次；如属预期需另行确认/验收。
- `verify_adapt.py` 更新：27 组 roll/pitch 自动起身后验证 FS→自动重接 `v454` `FLATWALK`（enter=1、FS=15 ticks、resumed=True、dt=0.005、qfrc=0）。

## 复验（P3，IsaacLab Python / MuJoCo 3.12.0，SIM_ONLY）

- 综合测试 **89 OK / 2 FAIL**（`eval/post_getup_reattach/test_unified_fsm_89_ok_2_fail.log`；2 FAIL 为基线已知 F160 lab+10° / flightB 楼梯，未放宽期望）。新增/更新：
  - 合成 roll150+pitch25 → 自动起身 → FS 15 ticks → **自动重接 v454**（FLATWALK，pilot 重置，零杆不漂）；`entry=1, first=58, FS_ticks=15`。
  - 自然摔：ctrl_200 flat full W+turn 0.8（t=1.32）→ 自动起身 → **重接 ctrl_200**（F160WALK）；v454 lab full W（t=2.92）→ 自动起身 → **重接 v454**（FLATWALK）。
  - 手动 0 取消自动后手动 u：到 FACTORY_STAND 但 **不** 自动重接（`resume_armed=False`）。
  - **W3L_2000 行走摔倒 → 自动起身 → 自动重接 w3l_2000**（F160WALK；sentinel 证实 `obs.hist`/`last_a` 清空；无 R/lane 重置；stick .8 驱动 dx=+0.385 m/30 拍 up .999）。
  - **FS 窗口按 k** → 立即切到 **w3l_3500** 并重接（F160WALK，pilot 重置，零杆稳）。
  - **F160 直连**：重接 armed 后零杆 40 拍仍 FS（不自动前冲）；前进摇杆 0.6 → 唤醒 F160WALK f160，dx=+0.680 m up .998。
- `verify_adapt.py`：`CANCEL OK` + **27/27** roll/pitch 自动起身→FS→自动重接 v454（`eval/post_getup_reattach/verify_adapt_27_reattach.log`；每条 `RESULT (..., 1, 15, True, up≈.9995, z≈.4463, ...)`；peak ≤.568, leg speed ≤3.71, over ≤.00210, clip 0）。
- 另一个 agent 的 `tests/test_proprio.py`：`PROPRIO_PASS 3.12.0 9 6480 1890 1440`（控制读 world 抛错测试仍通过）。
- P3 GUI：以 `./run.sh --lane lab`（默认 w3l_2000）重启，banner `[control] w3l_2000@proprio_r1+post_getup_reattach`；log `logs/gui_20261225_103224.csv`（0 error）。

## 边界

- **SIM_ONLY**；W3 两权重仍是 checkpoint-only 候选、非最终验收、不可真机；F160 已知 2 项楼梯回归未修复；R2 wheel-free 实验未纳入。
- 自动重接属于**控制状态机行为改动**：只对自动起身（guard→auto）生效，不改变手动站定后必须 R/READY 的规则；`auto_used` 每 reset 仅一次自动起身，重接后再次摔倒不会在同一 reset 内自动再起身。
- 未做真机/DDS/LowCmd/发布/部署验证；无实机航向/接触反馈等。

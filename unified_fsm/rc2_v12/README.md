# rc2_v12 — AS2W_RL_V12_SIM runtime embedded in the unified FSM getup

来源：`C:\Users\YuTao\Documents\ChatGPT\as2w\S8_live_audit\rc2\AS2W_RL_V12_SIM.zip`（SHA-256 `706d2ad3f0ed3398db3a3060995c190c666f034351c4580c71926264b25174ad`，29,524,972 B；原包完整副本在 `../eval/v12_getup/AS2W_RL_v12_SIM.zip`）。
V12 报告见 `REPORT.md`（原包）；完整评估/原包脚本在 `../eval/v12_getup/`。

本目录只放 FSM 运行所需文件（瘦身；无 18 个 STL / wide.xml / 训练 bank）：
- `selected.pt`（PPO 残差策略；SHA `b8ca3c05…`）
- `righting.py`（V12 状态机/Controller；`network(12)`）
- `landing.py`、`contact11.py`（Landing 修正 + compliance Adapt）
- `compliance.npz`（V12 采用：`yield .12, load .69, knee 5 Nm`；`onset 1.2, full 3.0, strength 13.0`）
- `policy_v10.npz`（`coef/blend/pred/lock/fric`）
- `control12_fsm.cpp` + `build_v12_fsm.sh`（由原 `control12.cpp` 修改，见下）

## 共享场景接入 · 2026-12-29

`build_v12_fsm.sh` 生成 `control12_shared.so`。`bind_v12` 检查 MuJoCo ABI 和当前模型的关节布局。C++ 只分配控制历史，`advance_v12` 直接使用主循环传入的 MjModel、MjData，`release_v12` 仅释放历史。这里不再加载 XML、复制机器人或覆写地形。旧版环境开关 V12_WIDE_COMPAT 已移除。

## 驱动（`../v12_getup.py`）

- `V12Getup(H=500, lag=8)`：H=500×40 ms=20 s；lag=8×1.25 ms=10 ms（V12 C/D10 已验证固定延迟）。
- 25 Hz 策略 / 40 ms（32×1.25 ms）；FSM GETUP 20 ms/tick，驱动每 2 tick 推进一次；在同一个模型中将每个 5 ms 主步细分 4 个 1.25 ms 力矩子步，返回前还原主步长、执行器参数和外力。
- 与原 `evaluate12.py` 相同：`selected.pt` 的 PPO 残差在 phases 1–4 门控为 0；Landing + compliance + V12 前髋 `.19 rad` 偏置；`trained.gain/correction/rate`；`blend` 上升功率规则。**注意**：原 C++ 的 `ref` 数组会原地累加；驱动每拍从被 C++ 修改后的 `ref_np` 重新构造 tensor（初版未重建导致失败，已修复并端口对拍）。
- 成功：`stable>=50`（连续 50×40 ms `s[0]==0 & s[7]>0 & s[6]<1 & phase==7`）→ FSM `FACTORY_STAND`（`v12 HOLD stable`）。
- 失败：`s[0]` 1–6（joint_limit/leg_speed/wheel_speed/leg_torque/wheel_torque/invalid）、7=exhausted、或 20 s 超时 → FSM `PASSIVE`（不自动重试第二次；重新 `u`/`8` 可重试 V12）。

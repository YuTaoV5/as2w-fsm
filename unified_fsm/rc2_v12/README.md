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

## control12_fsm.cpp 相对原 control12.cpp 的改动

1. `init(n,nth,q,v,xml_path)`：显式传入 FSM 世界 XML（`unified_fsm.py` 传 `sim.xml` = `env/world_f160.xml` 或 `--world`），不再硬编码 `wide.xml`；保留 `nq==23 && nv==22 && nu==16` 检查，去掉 `ledge` geom 检查。
2. `advance` 默认 **不再做 wide.xml 地形模式覆写**（`m->geom_pos[2]`、重力角、全体 geom 摩擦覆写都去掉）：FSM 直接使用自己的 F160 世界与实际 lane 地形（flat/lab/stairs/wide/stones…），机器人 qpos/qvel 从当前 FSM 状态注入（同一坐标/地形）。
3. 仅用于端口对拍的 `V12_WIDE_COMPAT=1` 环境变量：打开时恢复原 `control12.cpp` 的 mode/mu/斜率/ledge 覆写。用它对 `test.npz` 行 0–3 与原始 `v12_A.csv` 对拍：**reached 6.52/6.28/14.20/15.32 s 完全一致、全部 pass**（证明 Python 驱动端口正确；FSM 运行时默认关闭）。
4. 其余 800 Hz 本地环（V12 前髋偏置、compliance、qfrc、30/30/40/4 Nm、腿 6/轮 15 rad/s、0.010 rad 越界保护、hold/stable 判据、retry<=2）原样保留。

## 驱动（`../v12_getup.py`）

- `V12Getup(H=500, lag=8)`：H=500×40 ms=20 s；lag=8×1.25 ms=10 ms（V12 C/D10 已验证固定延迟）。
- 25 Hz 策略 / 40 ms（32×1.25 ms）；FSM GETUP 20 ms/tick，驱动每 2 tick 推进一次；每 tick 把 V12 世界 qpos/qvel 镜像到 FSM `sim.data` 供显示/遥测（FSM sim 在 GETUP 期间不自行 step）。
- 与原 `evaluate12.py` 相同：`selected.pt` 的 PPO 残差在 phases 1–4 门控为 0；Landing + compliance + V12 前髋 `.19 rad` 偏置；`trained.gain/correction/rate`；`blend` 上升功率规则。**注意**：原 C++ 的 `ref` 数组会原地累加；驱动每拍从被 C++ 修改后的 `ref_np` 重新构造 tensor（初版未重建导致失败，已修复并端口对拍）。
- 成功：`stable>=50`（连续 50×40 ms `s[0]==0 & s[7]>0 & s[6]<1 & phase==7`）→ FSM `FACTORY_STAND`（`v12 HOLD stable`）。
- 失败：`s[0]` 1–6（joint_limit/leg_speed/wheel_speed/leg_torque/wheel_torque/invalid）、7=exhausted、或 20 s 超时 → FSM `PASSIVE`（不自动重试第二次；重新 `u`/`8` 可重试 V12）。

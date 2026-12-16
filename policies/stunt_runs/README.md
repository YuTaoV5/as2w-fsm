# policies/stunt_runs/ — Stunt42（只保留 6 个 sim 成功技能）

来源：`as2w-stunt-mimic-20261210` 交付包 `as2w-stunt-mimic-sim-pkg-20261210/weights/runs/*/policy.onnx`。
交付包共 42 个 run（29 个 motion）；按交付包验收 `pass_functional` 仅 6 个通过，其余 36 个（动作未达标/摔倒）已从技能库移除，**只保留这 6 个**（且本机 FSM 复跑末态均站定，upright ≥ 0.99），重新编号 1–6（`index.json` 里 `src_index` 保留原 42 编号，便于对照 `eval/stunt_mimic/` 的复现记录）：

| 新# | 原# | run | motion | 帧 | 判定 |
|---|---|---|---|---|---|
| 1 | 12 | `H2Q_jump_s0` | H2Q_jump | 58 | functional |
| 2 | 29 | `Q2Q_back360_s436_warm_opt` | Q2Q_back360 | 122 | functional |
| 3 | 32 | `Q2Q_jump_s0` | Q2Q_jump | 92 | functional |
| 4 | 33 | `Q2Q_jump_s0_100iter_redo` | Q2Q_jump | 92 | **pass + track**（唯一全过） |
| 5 | 39 | `Q2Q_left360_s450_dr` | Q2Q_left360 | 103 | functional |
| 6 | 41 | `control_backflip_s436` | backflip-reference | 120 | functional（`settle` 重置） |

FSM 合同（与旧 11 个 STUNT 技能相同）：
- obs 57 = ang_vel_b×0.25 | projected_gravity_b | phase triple | 12 腿 q−nominal + 4 零轮 | dq×0.05 (16) | last_action (16)
- act 16 = 12 腿残差（scale 0.125/0.25/0.25，clamp ±0.19）+ 4 轮残差（scale 5.0，clamp ±6.0）；target = ref[phase] + 残差，腿 clamp 关节限位±0.008、轮 ±65
- 参考跑完后 hold 最后目标 1.0 s（对齐 `eval_closedloop --hold 1.0`），再按 `upright<0.80` 决定 `GETUP` 或 `FACTORY_STAND`（仅 `STUNTRUN`）。

触发：
- 键盘：`x` + 编号(1–6) + 回车；`x?` 列表。
- 手柄：`L2 + □/△/○/×/L1/R1` = #1..#6 直选；`L2 + ←/→` = 上一个/下一个；`L2 + R3` = 重放；`L2 + L3` = 列表。
- 无窗口：`./run.sh --headless --script "FACTORY_STAND:0.6,STUNTRUN:4:5"`。

注意：交付包验收环境地面 µ=1.0；本 FSM 世界地图 µ=0.62，落点/姿态可能略有出入；`control_backflip_s436` 的 `settle` 用名义站姿近似。

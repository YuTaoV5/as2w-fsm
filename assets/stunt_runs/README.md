# assets/stunt_runs/ — Stunt42 参考轨迹（保留 5 个 npz）

只保留 `policies/stunt_runs/index.json` 里 6 个成功 run 用到的参考：

| 文件 | 用于 | 来源（交付包） |
|---|---|---|
| `refs__H2Q_jump.npz` | #1 `H2Q_jump_s0` | `data/refs/H2Q_jump.npz` |
| `refs_opt__Q2Q_back360.npz` | #2 `Q2Q_back360_s436_warm_opt` | `data/refs_opt/Q2Q_back360.npz` |
| `refs__Q2Q_jump.npz` | #3 `Q2Q_jump_s0`、#4 `Q2Q_jump_s0_100iter_redo` | `data/refs/Q2Q_jump.npz` |
| `refs_opt__Q2Q_left360.npz` | #5 `Q2Q_left360_s450_dr` | `data/refs_opt/Q2Q_left360.npz` |
| `warmstarts__backflip-reference.npz` | #6 `control_backflip_s436` | `data/warmstarts/backflip-reference.npz` |

每份含 `targets` (T,16，interleaved FL,FR,RL,RR 各 hip/thigh/calf/foot)、`init_qpos` (23)、`init_qvel` (22)、`base_pos/quat` 等；`warmstarts` 为旧格式（无 `init_qpos`，FSM 用 `settle`=名义站姿重置）。

# assets/stunt_runs/ — Stunt42 参考轨迹（33 个 npz）

来自 `as2w-stunt-mimic-20261210` 交付包 `as2w-stunt-mimic-sim-pkg-20261210` 的 `data/refs`、`data/refs_opt`、`data/warmstarts`：

- 命名规则：`refs__<motion>.npz`（`data/refs/`）、`refs_opt__<motion>.npz`（`data/refs_opt/`）、`warmstarts__backflip-reference.npz`（`data/warmstarts/`，仅 `control_backflip_*`）。
- 每份含 `targets` (T,16，interleaved FL,FR,RL,RR 各 hip/thigh/calf/foot)、`joint_pos/vel`、`init_qpos` (23)、`init_qvel` (22)、`base_pos/quat` 等；`control_backflip` 的 warmstart 为旧格式（无 `init_qpos`，FSM 用 `settle`=名义站姿重置）。
- 参考选择规则与 2026-12-16 P3 复现脚本一致：`control_*` → warmstart backflip；`Q2F_front450_s436_dr` → `refs_opt/Q2F_front450_opt2.measure.npz`；`*_opt`/`*_dr`/`Q2Q_left360_s450_dr` → `refs_opt/<motion>.npz`；其余 → `refs/<motion>.npz`。
- 对应 42 个权重与编号见 `policies/stunt_runs/index.json`（`ref` 字段）。

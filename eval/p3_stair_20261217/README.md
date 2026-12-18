# eval/p3_stair_20261217/ — P3 楼梯专家包（存档，未接入 FSM）

按用户 2026-12-18 决定"**楼梯专家先不替换**"：交付包（U11a m40 主推 / U10a m120 备选）存档于
`policies/p3_stair_u11a_m40/`、`policies/p3_stair_u10a_m120/`、`docs/p3-stair-handoff-20261217/`；
独立模块 `tools/p3_stair_policy.py` + 黄金参考 `tools/p3_stair_ref_policy.py`；探针 `tests/probe_new_stairs.py`。

- 2026-12-17 的 FSM 集成实验（`P3STAIR` 自动接管台阶 B/C）已**回退**；当前 `as2w_fsm.py` 无 P3 集成。
- 新楼梯（宽踏面/长楼梯）与 P3 专家探针日志：`eval/world_wide_long_stairs_20261218/probe_new_stairs.log`。
- 能力边界/未达项/接入要点：`docs/p3-stair-handoff-20261217/00-ARCHIVE-NOTE.md` 与包内 `README.md`、`DEPLOY_EVAL_REPORT.md`。

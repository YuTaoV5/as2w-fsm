# tools/legacy/ — 历史脚本（仅存档）

这些脚本是开发过程中的一次性/专项工具（侧空翻 landing hold 变体审计、stunt 检查点扫描/评估、旧地图生成 `gen_terrain.py`、旧场景网格补丁 `add_*.py`、`test_sideflip_hold.py`、`sideflip_replay.py` 等）。
它们按**旧 P3 布局**（`/home/robot/as2w_fsm/...`、`flat/as2w_terrain.xml`、`stunt_scan/`、根目录 `sideflip/`、`as2w_fsm.py.bak-*`）写死路径，相关文件已移到别处或不随仓库提供，**不保证可直接运行**；当前回归以 `tests/` 为准。

`tools/patches/` 是 2026-12-08~12-16 期间对 `as2w_fsm.py` 的逐次补丁脚本（同样为历史记录，且源文件现已更新，不再按顺序重放）。

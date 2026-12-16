# eval/ — 评估与对照数据

- `y23/`：Y23 系列（v441/v446/v447/v448/v449）
  - `v441/`：v441 包内网格复现脚本（`grid441.py`、`pair441.py`、`score442.py`、`verify_package.py`、`conf_route.py`、`mj/` 等）与 `all441.csv`/`grid441.csv`；运行：`cd eval/y23/v441 && python grid441.py v449`（输出写 `grid441/`）
  - `entry_v446_v447_v448/`：v446/v447/v448/v449 入口条件日志（`entry447/448/449.log`、`flip_*.log`）与本机 grid CSV（`p3_grid_*`）
  - 根目录：`all441.csv`、`grid441.csv`、`grid441.py`、`pair441.py` 与 v398 同期文件
- `y22/`：Y22 旧评估（`mj_strict.py`、`lateral.py`、`slope.py` 等）
- `official/`：官方对照脚本（`flat_sim.py`、`run_flat.py`、`as2w_fsm_test.py`、`hs_lib.py`、`s2s_common.py`）
- `real_course/`：实验室真实楼梯场景 `as2w_real_course.xml`（与 `flat/as2w_scene.xml` 内嵌的 lab_stairs 对应）

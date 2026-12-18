# eval/world_wide_long_stairs_20261218/ — 宽踏面楼梯 + 长楼梯（新场景）验证

方案/几何：`docs/world-wide-long-stairs-20261218.md`。P3 楼梯专家包存档：`docs/p3-stair-handoff-20261217/`。
场景：`flat/as2w_scene.xml`（由 `flat/make_world.py` 重生成，geoms 249→267，+18 新楼梯 box、+2 相机）。

| 文件 | 内容 |
|---|---|
| `probe_new_stairs.log` | `tests/probe_new_stairs.py`：新楼梯精确 AABB/顶高/范围；**与其他 geom 重叠 none**；P3 专家独立探针（未接入 FSM）：宽踏面 3/3 TOP（9.9–12.1 s，up_min 0.93–0.94）；长楼梯 x0=-4.7/-4.4 2/2 TOP（4.8–6.2 s，up_min 0.84–0.89）、x0=-5.2（1.0 m 前）FAIL（漂出 1.6 m 梯段） |
| `fsm_flip_chain.log` | 新场景 `test_flip_chain.py`：**17 OK + 1 故意 PASSIVE**（与基线一致；宽踏面南移后不再干扰 (6,-8) 翻转空地） |
| `fsm_stair_assist.log` | 新场景 `test_stair_assist.py`：**53 OK / 0 FAIL** |
| `fsm_verify_v441.log` | 新场景 `verify_v441.py`：平走/lab 楼梯 1.2→x=10.83/flightB/碎石/圆锥/石阶与基线逐行一致 |
| `p3_gui_new_scene.log` | P3 新场景 GUI 启动日志（scene `flat/as2w_scene.xml`，DualSense 识别，0 error） |

复现（P3，`/home/robot/as2w_fsm`，venv `/home/robot/venvs/mujoco`）：
```bash
cd /home/robot/as2w_fsm && export PATH=/home/robot/venvs/mujoco/bin:$PATH
python flat/make_world.py
python tests/probe_new_stairs.py
python tests/verify_v441.py
python tests/test_stair_assist.py
python tests/test_flip_chain.py
```
SIM_ONLY：仅仿真；P3 楼梯专家未接入 FSM、未上真机。

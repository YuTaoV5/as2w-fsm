# eval/fsm_anymotion_split_20261216/ — FSM 原配置 + AnyMotion 独立脚本（最终方案）证据

方案与结论：`docs/fsm-original-anymotion-split-20261216.md`。
背景（统一迁移尝试与停止原因）：`docs/global-unify-migrate-status-20261216.md`、`eval/migration_20261216/`。

| 文件 | 内容 |
|---|---|
| `fsm_verify_v441.log` | FSM 原配置 `verify_v441.py`：与基线逐行一致（平走 1.2=1.094、lab 楼梯 1.2 到 x=10.83、flightB、碎石/圆锥/石阶 OK） |
| `fsm_flip_chain.log` | FSM 原配置 `test_flip_chain.py`：**17 OK + 1 故意 PASSIVE**（与基线一致） |
| `fsm_stair_assist.log` | FSM 原配置 `test_stair_assist.py`：**53 OK / 0 FAIL**（统一模型下曾 7 OK/46 FAIL） |
| `fsm_v398_unit.log` | `test_v398_unit.py`：rc=0（无输出=通过） |
| `anymotion_long_test.log` | `tests/test_anymotion_long.py`：**ALL ANYMOTION STANDALONE LONG-HORIZON TESTS PASSED**（逻辑；4 clip×2 轮位置承接 8/8；H2Q×5 漂移 +0.96 m；**104 全序列 strict 104/104、agree 104/104、path 50.2 m、不回起点**） |
| `anymotion_viewer_smoke.log` | AnyMotion 独立脚本窗口 smoke（DISPLAY=:1；DualSense ok；#100 锚点 (0,0)→(+0.03,0)；#2 锚点 (+0.03,0)→(−0.05,0)；播完留终点） |

复现（P3，`/home/robot/as2w_fsm`，venv `/home/robot/venvs/mujoco`）：
```bash
cd /home/robot/as2w_fsm && export PATH=/home/robot/venvs/mujoco/bin:$PATH
python tests/verify_v441.py
python tests/test_flip_chain.py
python tests/test_stair_assist.py
python tests/test_gamepad_unit.py && python tests/test_v398_unit.py
python tests/test_anymotion_long.py
DISPLAY=:1 ./run_anymotion.sh --clips 100,2 --cycles 1    # 窗口 smoke（Ctrl+C / 关窗退出）
```
所有结果均为 MuJoCo 仿真（SIM_ONLY）。

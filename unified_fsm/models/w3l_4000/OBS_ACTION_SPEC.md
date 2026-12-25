# 观测 / 动作接口速查（`w3L_4000`；与 `w3_env.py`/`w2_3_env.py` 一致）

## 观测 obs（策略输入；342 = 6 × 57）
- 单帧 57 = `[gyro*0.25 (3), gravity (3), cmd*[2.0,2.0,0.25] (3), dof_err (16), dq*0.05 (16), last_action (16)]`。
  - `gyro`：机身角速度（rad/s）；`gravity`：机身系重力方向（单位向量）；`dof_err`：16 关节位置误差（12 腿 + 4 轮）；`dq`：16 关节速度（rad/s）；`last_action`：上一拍 16 维动作；`cmd`：`[vx, vy, wz]` 指令（本体坐标系；`scaled = cmd * [2.0, 2.0, 0.25]`）。
  - 历史 6 帧：最新帧在前（`hist[0]` 当前帧；`_refresh_hist`/`obs` 实现见 `code/w2_3_env.py`、`code/w3_r05_tools/w3_env.py`）。
- 无地形 id / 无 critic 输入 / 无后处理；策略 ONNX 为 actor（encoder 命令盲；critic 262 维仅训练用）。
- 参考实现：`deploy_assets/code/w2_3_env.py::_frame/_refresh_hist/obs`；`deploy_assets/code/w3_r05_tools/w3_env.py::obs/crit`。

## 动作 action（策略输出；16）
- 顺序：`ACTION_ORDER` = 腿 12（FL/FR/RL/RR × hip/thigh/calf）+ 轮 4（FL/FR/RL/RR foot）；具体索引/符号见 `harness_mj.py` / `w2_3_env.py`（本包参考代码）。
- 后处理：`a = clip(action, -100, 100)`；`leg[:12] = default[:12] + 0.25 * a[:12]`；`wheel_target[12:] = 10 * a[12:]`；**r05/4000 轮目标再钳制 ±12 rad/s**。
- 执行器：腿 position kp=55/kd=2（eff 60/60/90/15）；轮 velocity kv=2.0/kp=0、力矩 ±15 N·m；默认站姿/复位高度按合同（d4/d5）。
- 频率：策略 50 Hz；物理 200 Hz（4 substeps × 5 ms）。

# AnyMotion 接入原版 AS2-W FSM · 2026-12-27

**SIM_ONLY · as2w-am-v010-fsm-live-r4**　P3 的 `/home/robot/as2w_fsm` 已更新。[逐技能表](skills.csv) 给出每个动作在默认方向及六个朝向的结果。建议先看 100、94、82，这三个入口通过了全部六个朝向和行走切换。运动门保持关闭。

## 操作

在 P3 进入 `/home/robot/as2w_fsm` 后运行以下仿真命令。第一条列出 104 个编号，第二条依次跳跃、后空翻、后腿站立并回站，第三条打开原版 FSM 窗口。

```bash
./run.sh --list-anymotion
./run.sh --anymotion 100,94,82
./run.sh --no-gamepad
```

- 窗口或终端按 Y、输入编号、按 Enter。例：Y100 回车。Esc 取消输入。若要使用手柄，直接启动 `./run.sh`。R2 搭配 □、△、○、L1、R1 分别对应 100、82、70、103、94。手柄只做了合成事件测试，未连接物理手柄。输入编号时按键用于编辑，结束编号输入后 0 或手柄 Select 可切入 PASSIVE。旧 PASSIVE 会自动转 S8 起身，不能作为硬件急停。
- Python 入口为 `fsm.request("AM/100")` 或 `fsm.request("AM/Q2Q_jump")`，控制循环需像主程序一样处理 self_stepped。只从 FACTORY_STAND 或 FLATWALK 接受请求。行走时先刹停，等站稳后执行。播放中拒绝重入，普通状态请求会被忽略。硬终止进入 PASSIVE。完整跟踪但评分未过时仍尝试正常退出，失败仍计入结果。
- `--anymotion` 自动使用无窗口模式，同一个会话按序执行，每次回站再观察 1 s。任一项不满足条件即停止后续队列并返回码 2。[实测连续七项](chain.log) 对应 `./run.sh --anymotion 100,94,103,82,70,54,7`，共 66.26 s 仿真时间，[轨迹](chain.csv) 未回原点。[失败测试](reject.log) 使用 `./run.sh --anymotion 102,100`，102 终止后未执行 100。原有 `--headless --script "FACTORY_STAND:1,AM/100:8"` 仍是定时脚本，时长需足够。
- 选择平坦空地。没有自动避障、选场地或瞬移。显式 R 或 Start 仍是原 FSM 手动复位。独立 anymotion.py、备用 unified_fsm 和真机部署均不作为本次入口。

## 数据和判定

| 测试 | 目标片段 strict | 回站并保持 1 s | 包含过渡和电机检查 |
|---|---:|---:|---:|
| [官方场景独立对照](native.csv) | 104/104 | 不适用 | 不适用 |
| 原 FSM，起始 yaw 为 0 | 99/104 | 101/104 | 94/104 |
| 原 FSM，全部六朝向试次 | 589/624 | 606/624 | 553/624 |
| 六个朝向均满足的技能数 | 95/104 | 100/104 | 76/104 |
| [从 v449 前进切入并再行走](moving.csv) | 39/42 | 42/42 | 39/42 |

- 每条试次均从新仿真实例站立 50 拍开始，初始 yaw 取 0、±0.3、±0.8、1.57 rad。624 条都进入目标片段。按每个物理步检查 MjModel 和 MjData 身份、步间 qpos 和 qvel 连续性，并检查每拍仿真时间增加 20 ms。各朝向为确定性测试，不能当作随机部署成功率。行走专项另用七个编号，按六个朝向依次等待 25 至 150 拍，前进命令 0.4 m/s 保持 80 拍，再请求动作。回站后重新行走 60 拍。103 左侧翻有三次 xy 误差约 0.353、0.452、0.389 m。
- strict 使用官方 eval.py 的片段判据。须跟踪到底、累计旋转误差绝对值及末端姿态误差各小于 30°、最大高度误差小于 0.08736566 m、末端水平误差小于 0.35 m。高度阈值取发布 spec 中 golden 的未舍入值。官方对照使用 scene_323.xml、发布 ONNX 和现有独立 runner，后者使用 spec 四舍五入的初高，阈值 0.087375 m。回站检查另要求腿偏差 <0.15 rad、水平速率 <0.08 m/s、角速度模长 <0.3 rad/s、upright >0.98，随后保持 FACTORY_STAND 且 upright >0.98 达 50 拍。
- passed 要求目标及其所有前后置过渡均满足 strict，且每段 PMSM 报告最大值 ≤1、越界百分比为零并回站。未给百分比放宽浮点容差。默认方向下 3、18 落点偏差过大，53、85、102 提前终止。76、99 的包络峰值约 1.018、1.153。22、39、41 仅出现双精度末位越界，保守记失败。六朝向合计 18 条试次峰值超过 1+1e−12，最高 1.16055。该数仅作诊断，未替代原判据。每个片段的未舍入峰值在 part1.csv 至 part6.csv 的 segments 列。53 和 102 的目标跟踪六次均未过。
- 独立回放按参考首帧初始化。原 FSM 保留现有地图、惯量、摩擦、碰撞模型和机器人实时状态。两者共享策略，初始条件和物理模型不同，结果单独统计。测试未涵盖实机时延、冲击、热裕量、随机扰动和硬件安全。

## 接入路径和来源

[上游项目](https://github.com/fan-ziqi/anymotion) 与 [v0.1.0 发布页](https://github.com/fan-ziqi/anymotion/releases/tag/v0.1.0)。工作站只读参考位于 `01-参考项目/开源项目/anymotion-main`。本次以 P3 的 `/home/robot/anymotion-20261216/anymotion-src` 及其同级 release 为准。[上游文件指纹](original.sha256) 和 [FSM 指纹](source.sha256) 可核查。best.pt 为 54b1a48d…，发布 ONNX 为 6dd593ac…，spec 为 12f3f641…，Y23 地图 d2289c97…。旧 policy.onnx 是重导出件 15da4322…，未覆盖。

[主程序](../../as2w_fsm.py) 的 ANYMOTION 状态调用[适配器](../../anymotion_fsm.py)。按关节名从每腿四轴映射到 FSM 的十二腿加四轮，模型髋符号 +1。按 spec 生成历史 10×60、目标 470 和 16 维动作，按真实位姿对齐参考航向与水平原点。修正共享解析器读取 16 轴 velocity_limit 的方式，四轮均限 ±98.47 rad/s。Q、H、F 分别为四足、后腿和前腿支撑。需要时使用 Q2F、Q2H、F2Q、H2Q 策略段过渡。站姿到准备姿态用 55 拍，结束后 100 拍平滑回站。所有片段使用 50 Hz ONNX、每拍 4 个 5 ms implicitfast 子步和发布 PD/PMSM。每拍用 finally 恢复 FSM 原求解器和执行器配置，未调整惯量、摩擦或接触参数。3.2.3 缺少官方新版的 ccd_iterations 字段。准备、回站、刹停和恢复属于 FSM 仿真包装，不具有真机授权。

[早期探针](probes) 中 r1 使用 800 Hz 显式 PD，r2 增加子步扭矩限幅，r3 切换为发布版隐式伺服。r4 保留硬终止，允许完整但评分不通过的片段尝试退出，并使用 golden 高度阈值。不同版本结果未合并。原版主脚本 bf9045a2… 已备份于 before.tar.gz。全量测试主脚本 4f230190… 与安装版 766f6be9… 的[差异](viewer_exit.diff) 仅涉及窗口退出。适配器 SHA256 028be99e32655e9280ec0d23639e16c582957bcf34a3f59dd99663cff0eee309。

## 复跑

P3 使用已有 mujoco-l40match，Python 3.12.3、NumPy 1.26.4、MuJoCo 3.2.3、ORT 1.23.2。运行脚本优先选择该环境。工作目录为 /home/robot/as2w_fsm。

```bash
set -e
export PATH=/home/robot/venvs/mujoco-l40match/bin:$PATH CUDA_VISIBLE_DEVICES="" OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
sha256sum -c --quiet eval/anymotion_live_20261227/source.sha256
(cd assets/anymotion && sha256sum -c --quiet reference_v010.sha256)
out=$(mktemp -d)
python tools/anymotion_run.py --headless --all --onnx assets/anymotion/release_v010.onnx --spec assets/anymotion/release_v010.json --out "$out/native.csv" --compare eval/anymotion/official_skills.csv
for i in 1 2 3 4 5 6; do
  python tests/test_anymotion_live.py "$out/part$i.csv" --sweep --start "$i" --stride 6
done
python tests/test_anymotion_live.py "$out/moving.csv" --moving
python tests/summarize_anymotion_live.py "$out"
LIBGL_ALWAYS_SOFTWARE=1 xvfb-run -a python tests/test_anymotion_switch.py --viewer "$out/viewer.csv"
python tests/test_flip_chain.py
python tests/test_gamepad_unit.py
python tests/test_v398_unit.py
python tests/test_anymotion_long.py
```

[窗口验证 1](viewer1.log) 和 [验证 2](viewer2.log) 均在 Xvfb 用合成回调发出 Y100 回车，正常返回并退出。首次关窗时渲染线程退出竞态已修复，初查保留在 viewer_first_issue.log。已检查中断、错误编号、重入和子步异常恢复。旧空翻链仍为 17 OK 加主动中断 1 FAIL，未解决该历史起身问题。独立长程测试仍为 104/104。F160 只做原 120 帧接口对拍。此次未下发任何硬件命令。

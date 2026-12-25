# W3 行走控制与物理模型复核 · 2026-12-25

P3 的 /home/robot/unified_fsm 与本地同版。SIM_ONLY，控制版本 w3l_2000@proprio_r1。旧版备份、测试原始输出和交叉测试脚本位于 P3 /home/robot/fsm_proprio_r1/。以下仅用于仿真研究。

## 改动与控制边界

- 所有行走模型取消外部航向参考、纠偏及启用选项。旧 --no-heading 保留为空操作。W3 指令只取操作者三轴、手动慢速和训练量程映射。摇杆归零即三个指令同时为零，不强制关节动作归零。保留模型自己的本体反馈。相机和日志可读世界状态。
- W3 使用 6×57 历史、IMU 等价角速度和重力投影、关节位置偏差（屏蔽轮累计角）、16 轴速度、上次动作及三轴指令。腿目标为默认值加 0.25 倍策略动作，轮速为 10 倍动作。腿 55/2，轮 0/2，策略 50 Hz，物理 200 Hz。无图外航向或地形反馈。仿真传感器为理想读数，未模拟 IMU 偏置和通信延时。
- 旧 F160 原生分支只收前进，保留 30 拍启动和 ONNX 内的 EMA、轮速上限，取消依赖真实仿真接触力的图外软限位。旧 v449/v454 的输入速率限制和模型合同换算保留，均不使用航向。S8 起身完成检查移除世界 Z，保留 2 秒姿态和关节偏差检查并复用 S8 的陀螺仪与关节静稳条件，不能辨别被吊起等非常规支撑。跌倒保护、站定及起身是单独控制状态。
- run.sh 与训练入口统一到 /home/robot/IsaacLab/.venv/bin/python，MuJoCo 3.12.0，ONNX Runtime 1.26.0。旧 GUI 为 3.2.3 / 1.23.2。保留原场景及机器人参数。

## 测试结果

1. 见 results.txt。两个运行环境各 9 个模型、6 个初始朝向、6480 拍，禁用遥测并让任何控制路径读取真实 yaw、位置、机体线速度、接触查询时抛错。每个环境中 W3 两个模型合计 1440 拍的独立观测重建、ONNX 动作及最终 16 轴目标逐值一致。旧模型的零指令检查针对 FSM 的指令接口。虚拟显示器启动 15 帧通过，未触碰实际手柄。
2. P3 logs/gui_20261225_092722.csv，SHA256 3844b8375ae5f85803dffcf226ee778186492f71e53a5d7c6e76841023ce5f31。取 flat 行走 1820 帧的记录摇杆值重新闭环运行，不强制恢复旧位姿。325 帧松杆，旧记录 325 帧 |cmd_wz|>0.05，新版 0 帧非零。最低 upright 0.9963。
3. flat.jsonl 和 match.jsonl 分别保留 GUI 地面和训练地面 solref 的结果。仅在独立世界保留机器人与原平面，未移动机器人或重置行走状态。2 权重 × 4 指令 × 6 朝向 × 2 种接触配置，每组 60 秒并松杆 3 秒，96/96 全程行走态。六朝向是确定性重复，不能视作随机扰动泛化。W3L_2000 指令 .35/.45/.60/.70，GUI 地面 2–60 秒平均实速 .374/.536/.551/.553，训练地面 .373/.539/.552/.555 m/s。全程没有轮目标超过 12 rad/s。max_pose_change 是 2–4 秒与 58–60 秒的各关节均值差绝对值最大值，W3L_2000 原地面最坏 0.071 rad，不能代替姿态带或跌倒验收。
4. 旧综合测试 86 通过、2 失败，未放宽或改写期望。旧 F160 八项楼梯测试按原版/新版及两个运行环境交叉实测，见 f160.txt。原版旧环境 8/8，原版训练环境 7/8。新版旧环境 6/8（lab +10°、long），新版训练环境 6/8（lab +10°、flightB）。航向和接触限位同时移除，不能单独归因。未对 W3 重跑全地形最终门，不借用旧版验收。引用官方基准：root 高于接触面约 0.39 m、pitch 约 ±32°、单轮抬升 4–7 cm、周期 0.43–0.57 s、轮持续滚动，来自《官方楼梯步态基准》§2–§4。该基准仅用于楼梯。

## 实机差距

- 见 static.json、plant.txt。与官方 unitree_ros_AS2W/资产/as2w.urdf 比较，16 处关节安装位置和轴向一致。URDF 26 kg，仿真 27.512 kg（+5.82%），基座质量 10.08 与 12.092 kg，基座质心 x 35.002 与 45.707 mm。URDF 标称值不代表现场含载荷实测。与 W3 训练世界对拍，机器人质量分布、惯量、运动范围、执行器及求解器已查项目一致，GUI 地面 solref 为 0.02 1，训练为 0.007 1，未改默认地面。
- 取 05-实机数据与现场/现场日志/楼梯/1222/2/logs/field_sessions/20261222-200756_v66glideland-fsall16-k1012-1222，末尾异常截断仅用前段。遵循 04-部署/硬件合同与映射/hardware_contract.md 和 2026-12-01 修订，按物理槽重排，髋实机/仿真均 +1，四种符号敏感度见 JSON。固定站姿 tick [1944000,1968000)，同腿目标 200/4，六个连续 4 秒窗口共 12000 帧，与仿真后 5 秒中位数比较。髋、大腿、小腿窗口中位数的平均绝对差 0.0182/0.00223/0.00519 rad。实机轮 kd 0.5，仿真 2，非全合同一致。
- dynamic.json 为此前实机首次进入 55/2 平地控制的前 3 秒，tick 1969886 起。离线固定回放 600 个 5ms 点，按最近已发命令零阶保持，对下一拍 LowState 线性插值，仅调用同档腿 55/2、轮 kd1 的仿真执行器。平地与静止起步为假设，未对齐传感器延时和接触初态。腿角度平均绝对差 0.02794 rad，轮速 0.559 rad/s，绝对差 p95 为 0.0725 rad 和 1.553 rad/s。2400 个轮轴样本中 248 个目标超过 ±12 rad/s，实测反馈 46 个超过该范围。上限约束的是仿真目标，不能据此认定真实驱动饱和。以上使用的是旧模型实机指令，无法证明 W3 kd2 动态保真。没有调整惯量、摩擦、执行器或延迟。
- 权重 SHA256 2a3d1023148b4a3053ad43f117733d8d05897317d4afddb4612c745e4e0414d7。训练根 /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/w3_r05，contracts/w3_contract.json SHA256 50c899522fd2faf835817a2c1b0a7f654e769ff73a745289328095f209fb7657。源日志与参考模型哈希见 static.json。

## 复跑

P3 从 /home/robot/unified_fsm 执行，正式训练世界仅作只读参照。原 flat 出生点位于障碍路线，独立平面用例单列。

```bash
export PATH=/home/robot/IsaacLab/.venv/bin:$PATH OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
python tests/test_proprio.py
python tests/flat_proprio.py
python tests/flat_proprio.py --training-xml /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/w3_r05/worlds/w3_world.xml
python eval/proprio_r1/tape.py logs/gui_20261225_092722.csv
python eval/proprio_r1/plant.py
python eval/proprio_r1/stand.py
python tests/test_unified_fsm.py
```

实机对照在本地同目录执行 python eval/proprio_r1/extract_start.py，自动执行 check_real.py 并生成 start_cmd.txt 与 start_ref.txt。仅将 start_cmd.txt 放到 P3 同一相对路径，执行 python eval/proprio_r1/replay_start.py，取回 start_sim.txt 后本地执行 python eval/proprio_r1/compare_start.py。站姿仿真 JSON 由 stand.py 生成。

> 2026-12-25 增量：自动起身后重新接入权重（`proprio_r1+post_getup_reattach`）— 见 `../docs/post-getup-reattach-20261225.md`。综合测试 89 OK / 2 FAIL（2 项为本文已知 F160 楼梯回归）；`verify_adapt.py` 27/27 自动起身→FS→重接 v454；`test_proprio.py` 仍 PASS。

# AS2W Mode2 落地 V1.3 · 第 5600 轮

本包供独立编译、离线审计和只读核对。交付等级 DRY_RUN_ONLY。USB 或 WiFi 双击执行只读检查。运动按键链未开放。只读会话依次校验模型、执行 startup audit、读取 1 秒 LowState。该低层读数要求 mode_machine=2 且不少于 100 包。

## 模型与入口

CMake 选项 AS2W_LANDMODE2，构建目录 build-landmode2，模型配置 models/landmode2/deploy.yaml。将 MANIFEST.json 中的 model 路径和 SHA256 与实际文件核对。ORT 1.22.0，控制周期 20 ms，53 维观测、16 维动作。策略观测按 FR、FL、RR、RL 排列，姿态观测中心来自 Mode2。零运动命令，从上游最后实际下发的腿位置和轮速目标初始化动作历史。四足目标每腿为 [0, 0.65, -1.3] rad。

入口为 Mode2 滑行 V1.1-3000 停稳、指令和外力归零，平面速度 ≤0.02 m/s、航向角速度绝对值 ≤0.03 rad/s 持续 0.5 s。上游前腿的 Kp 为 [4,2,25]，Kd 为 [0.2,0.2,0.8]。LAND 的腿为 40/1，轮为 0/1。该交付件提供 LAND 阶段。1203 中的 B14000 和 glide-26000 是编译框架的历史依赖，未作为 Mode2 的上游验证。策略应接收真实停稳状态及最后下发目标。训练按 70% 空载和 30% 背箱采样，箱重 1.5～3 kg。

训练使用每轮 Fz > 5% 体重且总 Fz > 40% 体重，连续 40 ms 后解除前轮速度目标 ±2 rad/s 的限制。1203 现场框架以机身重力投影 gz ≤ −0.96 连续 3 个控制拍作代理。该差异尚待部署方核验，不能用 IMU 姿态确认严格交接。

## 验收与回滚

本包只交付 landmode2 单阶段。保留原组合状态机，1203 历史三段示例仅供编译。采用滑行 V1.1-3000 的停稳状态，未覆盖其他上游模型。仿真按七次现场记录的时序，从 PolicyLand 直接转 FixedStand，跳过 ReturnStand。LAND 开始后 3.02 s 进入插值，3.44 s 达到固定站立增益（腿 200/4，轮 0/0.5）。固定站立腿目标按 FR、FL、RR、RL 排列，髋外展角依次为 0.15、−0.15、0.15、−0.15 rad，大腿 0.6 rad，膝 −1.2 rad。插值记录见 evidence/ramp.csv。

- 本次重新编译的 C++ 控制器在 MuJoCo 中按 IMU 条件闭环运行 56 条，每条 5 s。空载、1.5、2.25 和 3 kg 各 14 条，均确认四轮承重且最后 1 s 持续承重。带载最大后移 42.74 cm，最大侧倾 1.83°，PD 目标最多越过 URDF 限位 3.43°，仿真实际关节角距限位最少 10.36°。未验证实机冲击和外部组合状态机。
- 复核同一断点的 PhysX、MuJoCo 训练侧留出集。每个引擎空载 68 条、背箱 70 条，每条 10 s。主判据 276/276，严格触地 0/276，前轮首触冲击偏大。该组用承重锁存，右后膝目标最大越界 3.30°。N 取空载 261216000，P 取背箱 261213050，W 取两个引擎目标越界最大的背箱 261213093 和 261213090。两个引擎均附这四条原始轨迹。详见 evidence/cases.csv 和 sim2sim.json。
- 交付等级 DRY_RUN_ONLY。USB 和 WiFi 启动入口均只读，拒绝 -go。无运动按键链。部署方须在 CPRO 复核 ARM64 构建、CTest、审计、哈希、启动工程和 LowState。运动准入关闭，触地冲击、目标越界和现场交接仍需独立验证。退出只读会话后可恢复上一套已验收软件及匹配配置。

## 文件身份与回放复核

第 5600 轮训练断点 SHA256 为 `8512b502dc84bdffc177df025220ab482e4229e4d7a2c352b01cae4d68027ad8`。ONNX SHA256 为 `72728bad68ae1552c22bb55151e3362018a04d37ff3c53e24cfa6dae3beb15e3`。

evidence/onnx-closed-loop 下的 results.csv 与 56 条 NPZ 记录本次闭环复测。文件名前缀 mj2000 标识上游停稳状态来源，实际落地使用 5600。每 20 ms 记录浮基位置、速度、控制器输出和锁存状态，每 2 ms 记录四轮法向力。back、rebound 单位为 cm，side、over、margin 单位为度，peak 为单前轮触地 40 ms 峰值与含载整机重力之比。

回放仅取 FixedStand 接管前的 LAND 帧，注入已记录的历史和承重确认状态。接管首拍与 IMU 连续三拍判据另由 CTest 验证。

从解包根目录执行以下离线复核，使用本机编译的 replay。138 条轨迹各 151 帧，姿态使用 wxyz，关节按训练顺序存储。x86 审计日志中出现的三阶段按键文本来自 1203 通用框架。本构建仅执行 offline-audit，运动入口已关闭。

```bash
python3 tree/tools/land_cpp_parity.py \
  --tape evidence/physx/sensor_tape.npz \
  --replay tree/build-landmode2/deploy/robots/as2w/landmode2/as2w_landmode2_replay \
  --yaml tree/models/landmode2/deploy.yaml --workdir /tmp/landmode2-parity
```

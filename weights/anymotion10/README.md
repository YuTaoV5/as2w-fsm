# AS2-W · AnyMotion 十动作部署交付包 r1

**交付状态为 HOLD，仅供 Orin 侧集成与离线回放。** 十份权重均来自 P3 的独立训练结果，保留 `sim_only=true`、`promotable=false` 和 `hardware_enabled=false`。本包不连接机器人，不含电机发布器、开机服务、遥控接管或运动启动脚本。不要接入 H3D、DR199 或旧 Q2Q 单跳发布器直接执行。

## 接收后先核对

在包目录外核对同名 ZIP 的 SHA256 文件。解压至新目录，保留完整结构。Windows 在具备依赖的环境运行 `CHECK_OFFLINE.cmd`。Linux 使用下列命令，输出日志请放在包目录外。

```bash
sha256sum -c --quiet SHA256SUMS
python3 -B verify.py --list
python3 -B verify.py --clip 100
python3 -B verify.py --negative
python3 -B verify.py --status
```

`--negative` 同时执行全部动作和异常输入检查。退出码 0 表示对应离线检查通过，2 表示检查失败或参数错误，最后一行预期返回 3，表示硬件未放行。依赖缺失或任何非预期退出都应停止。校验器检查清单外文件，不要把虚拟环境、额外模型或日志放在包内。哈希校验用于识别文件不一致，不提供数字签名。

依赖见 [requirements.txt](requirements.txt)。需要 Python 3.10+、NumPy、PyYAML 和适配所在平台的 ONNX Runtime CPU。模型 IR 8、opset 17。已测 x86-64 Windows 与 P3 Linux。Orin 的 ARM64 Python、ORT、依赖 ABI、延时和退出行为未测，未打包平台二进制。离线回放不需要 MuJoCo、训练环境或 Unitree SDK。

## 模型索引

| 目录 | 动作 | 权重 ID | 策略帧 | 跟踪时长 |
|---|---|---|---:|---:|
| [094](models/094/deploy.yaml) | 后空翻 | am-dr-94-r2-e9 | 155 | 3.10 s |
| [095](models/095/deploy.yaml) | 后空翻转体 | am-dr-95-r9-e6 | 159 | 3.18 s |
| [096](models/096/deploy.yaml) | 后空翻两周 | am-dr-96-r9-e3 | 162 | 3.24 s |
| [097](models/097/deploy.yaml) | 前空翻 | am-dr-97-r4-e6 | 158 | 3.16 s |
| [098](models/098/deploy.yaml) | 前空翻转体 | am-dr-98-r4-e6 | 167 | 3.34 s |
| [100](models/100/deploy.yaml) | 原地跳跃 | am-dr-100-r6-e3 | 129 | 2.58 s |
| [101](models/101/deploy.yaml) | 跳转 180° | am-dr-101-r5-e3 | 141 | 2.82 s |
| [102](models/102/deploy.yaml) | 跳转 360° | am-dr-102-r4-e9 | 161 | 3.22 s |
| [103](models/103/deploy.yaml) | 左侧翻 | am-dr-103-r2-e9 | 147 | 2.94 s |
| [104](models/104/deploy.yaml) | 右侧翻 | am-dr-104-r2-e6 | 147 | 2.94 s |

每个目录内 `policy.onnx`、`reference.bin`、`deploy.yaml` 和 `selected.json` 配套使用。99 号是原版回退测试动作，不在十个补强权重内，未收录的编号会拒绝加载。完整 SHA256、文件路径和编号见 [models.csv](models.csv)。[manifest.json](manifest.json) 用于载入，公共配置见 [contract.json](contract.json)。此 YAML 是本包专用模式，不能作为行走权重的同名文件替换。

## 集成接口

[am10.py](am10.py) 提供状态转换、历史更新、策略推理、动作还原、子步限幅、跟踪保护及回站目标计算。[verify.py](verify.py) 演示如何按时间顺序处理记录。每次动作从稳定站姿之后创建单独实例。禁止跨动作续用历史。

- `state_from_record(record, base_height_m=...)` 输入为已解码的 HG LowState 形状记录。取前 16 槽位置、速度、机体到世界的 wxyz 四元数、机体系角速度和同时间基准的基座高度，合计 40 个值。高度必须有独立、明确的地面基准。缺失时不能用参考值代填。该函数不检查 DDS 来源、CRC、时间戳或模式。
- `Motion(100).sample(i, state)` 的同一实例从 i=0 开始，每个 5 ms 子步调用一次。返回 3×16 的离线对照值，三行依次为目标、KP、KD，按 DDS 槽位排列。前 12 槽目标为腿角 rad，后 4 槽为轮速 rad/s。只包含数值，不产生 LowCmd。缺帧、重复、超长、异常输入或保护触发后实例失效。
- AnyMotion 顺序为 FL、FR、RL、RR，每腿 hip、thigh、calf、foot。对应 DDS 槽位为 `3 4 5 13 | 0 1 2 12 | 9 10 11 15 | 6 7 8 14`。读状态、写目标分别全 +1。工厂站姿 raw 髋角为 FL/RL −0.15，FR/RR +0.15 rad。历史起身轨迹仅做离线参考，`config/stand_reference_plus1.csv` 已按腿重排并完成一次髋符号转换，禁止再次取反。该文件不由推理器播放。
- 输入 `obs_hist` 为 float32 [1,10,60]，首帧复用十次，上一动作置零。独立输入 `goal` 为 float32 [1,470]。输出 `action` 为 float32 [1,16]。轨迹每行 515 个小端 float32，最后一行为终点比较帧。按 50 Hz 更新历史与动作，按 200 Hz 用反馈重算 PMSM 限幅。各轴增益和尺度随配置加载。
- 对照覆盖 55 帧准备、表内策略帧及 140 帧回站。原版仿真另有动作前站稳判断、动作后稳定性和严格评分、被动模式及成功接回 H3D。离线适配器不执行这些宿主状态切换，不包含 H3D 权重。计算完最后一帧不代表已站稳或可切换策略。

## 验证与限制

[Windows](evidence/windows.log) 与 [P3 Linux](evidence/linux.log) 两端均完成十个动作的同输入回放，覆盖 1,526 帧推理、13,904 个 5 ms 子步。与原控制器相比，观测、策略输出、轮目标和增益最大绝对差为 0，腿目标最大绝对差为 2.78×10⁻¹⁷ rad。异常测试覆盖错配权重与轨迹、未知编号、错误状态、乱序与漏帧、损坏输入、三类跟踪保护和故障锁存。对照数据由 [P3 采集脚本](evidence/p3/capture.py) 在冻结的统一仿真环境提取，需原实验目录才能重新采集，成品回放仅需包内 NPZ。日志内校验文件数对应加入日志和说明前的验收版本。另见 [状态符号审计](evidence/state_sign.log)。

[独立扰动复核](evidence/summary.csv) 中 1,280 次有 826 次成功、89 次动作中断、365 次回站未通过。95 和 97 号前腿小腿着地制动越界分别有 4 和 26 次，最长连续 20 和 15 ms。104 号有 21 次中断。89 次中断里有 68 次末步四轮均无接地载荷。8 次仅因浮点边界未通过，未改原评分。详见 [逐次记录](evidence/trials.csv) 和 [越界记录](evidence/events.csv)。这些是原仿真输入记录，不是板端或实机数据。

**实机放行仍缺少** 适用于这十个动作的硬件合同、板端同输入对拍与调度时延证据、可信高度及位置估计、站稳及回切验证、空中异常处置、着地制动能力证据、唯一写端、遥控与失联处理、独立急停和退出验证。不要把仿真 PASSIVE 直接当作实机急停。现场接管、起身、接入、运动和回切需要按项目规定另行授权。本包没有可切换为实机的运行参数。

## 来源

P3 冻结目录为 `/home/robot/anymotion-dr-20261229-hA50bZ`。[源清单](evidence/source_bank.json) 固定十个 ONNX 和参考文件。[原版参数](config/release_v010.json) 含完整目录元数据，仅交付上表十个动作文件。基线 ONNX SHA256 为 `6dd593acf9028d9e390d266f5d801d7cc5ccddc3a5dd65d886efa930fe4390a5`，补强直接更新 ONNX 的 `dec.8.weight`，没有单独的补强 PT。配置中的 `actual_runtime_flags` 由原版发布规范与存档的 AnyMotion 推理等价证据整理，未沿用旧 R7 的起跳时序、实机门限或运动许可。过渡参数依据 P3 统一仿真控制器与捕获的站姿参数。供项目内部集成使用。

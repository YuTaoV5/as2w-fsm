# AS2-W · F160 上楼策略交接
**SIM_ONLY · motion_gate=CLOSED · hardware_enabled=false**

仅供项目内部离线研究。没有 DDS 发布、远程启动、自动接管或设备控制入口。先读此页，再读 [接口与真机移植检查](SIM2REAL.md)。任何动作逐次取得现场人员明确许可，仍须独立通过各门。不得覆盖原系统或通过改布尔值放行。

## 身份
唯一模型为 v453_rlfix_l28_broad_s601 第 160 次更新，PT SHA256 866fc62dd1b77ea0a89dbb108823b541da51eb3208eebfcd5e0a6272f4d5a405，ONNX SHA256 c7bb0577191692e352d6ef3a21c9a69ccd291ca2acc1cf1577c804dd83ce22fb。policy.onnx 与 export.json 必须同目录。PT 只用于追溯，回放只加载 ONNX。identity.json 和 export.json 保留训练机历史路径。源目录为 P3 的 /home/robot/AS2W-Agent-1218/rl/v453_rlfix/mj312/F160，父点 LEGMODE28 m150。旧目录中的 F160 与 Speed1 S10–S50 不能混用。
选它作为综合研究基线，因为短梯、长梯和复用留出集表现较均衡。它不能稳定跟踪 vx，尤其低速会显著超速。它是上楼 actor，不包含下楼专家、平地专家、路由、半阶停车、跌倒恢复或 v449 的记忆接口。

## 接手顺序
解压后进入本目录。P3 可用 ~/IsaacLab/.venv/bin/python 替换下面的 python。验证包体只依赖 numpy 和 onnxruntime，仿真另需 mujoco。原 P3 组合为 Python 3.12.16、numpy 2.5.5、onnxruntime 1.26.0、mujoco 3.12.0。先核对外部 .sha256。不要从不可信来源反序列化 PT。
~~~bash
python -B verify.py
python -B replay.py --suite base --workers 2 --out ../F160-base
python -B replay.py --suite all --workers 8 --out ../F160-exact
python -B replay.py --suite all --historical --workers 8 --out ../F160-old
~~~
每次指定新的输出目录。verify 校验 SHA256SUMS、核心模型和 map、关门状态以及 120 帧逐步 CPU 推理。回放会检查文件完整性、套件唯一性和 ONNX 身份，输出 JSON。匹配数比较成功、跌倒、结束时间、末端 x 和峰值倾角。仅退出码 0 不能代表运动通过。匹配数不满先核对版本、几何、初态和逐帧接口，禁止直接接受不同结果。

## MuJoCo 对照
以 evidence/exact 为默认，--historical 读取 evidence 根目录历史参考。dev132 是 22 格各 6 种子，blind30 已反复使用，extra 前 120 条是随机组合，其后 192 条为四级 8 档速度，最后 48 条为十级直梯。默认基准 4 级 16×30 cm，vx 0.32；每次先执行 30 个零指令策略周期，保持历史，再给指令，外部航向保持按初始角误差限幅 ±0.6 rad/s。四轮满足 run_matrix_mj._top_ok 连续 0.30 s 计成功。不能把登顶当稳定停车。
 
|默认精确几何|通过|跌倒|超时|
|---|---:|---:|---:|
|dev132|126|5|1|
|blind30|27|3|0|
|随机120|83|36|1|
|四级变速分档|190|2|0|
|十级变速分档|44|3|1|

速度是各次固定值 0.30 至 0.65，步长 0.05。训练 vx 0.30–0.45。域外结果仅诊断。旧缓存按阶高与踏深保留两位小数命名，46 个场景与声明几何不一致；历史模式仅用于复现（见 evidence/legacy.json 的 cid → 实际阶高、踏深，单位米）。原随机集 84 成功、35 跌倒、1 超时。两种口径不得拼接。原始记录可能有 R6b 占位名，以逐条 onnx_sha256 为准。
 
## 交付清单
- contract.json 为本次评估接口快照。train_config.json 为实跑训练参数。尚无完整 actual_runtime_flags 到硬件的等价证明。
- sim/ 内为从 P3 的 acceptance/harness_mj.py、run_matrix_mj.py、stage2/tools/traj_recorder.py 和 stage2/suspicion-20261219/suspicion_probe.py 抽出的本地运行代码。robot.xml 及 meshes 来自项目已有 as2w-evalmj-20261209 与 as2w-eval-align-20261209。运行时重定位资源，按精确几何建临时缓存。项目内部使用，外发前另核许可。
- offline.py 和 golden.json 提供纯文件接口对拍。SIM2REAL.md 是下一位 agent 的工作清单。不得由本包生成上机授权。
- 评估后按 policy_id、模型和 map 哈希、环境版本、具体命令及每格成功/跌倒/超时留档，分别写明 continue_training 和 promotable。缺试次、缺字段、非有限数、重复 tag、哈希异常均停止晋级。

## 复跑环境与证据
P3 使用 Python 3.12.16、MuJoCo 3.12.0、NumPy 2.5.5、onnxruntime 1.26.0。见 evidence/exact3.log 和 evidence/old3.log，两套各 522 次均匹配各自参考结果。Windows MuJoCo 4.0.1 的 6 次冒烟均登顶，但轨迹指标匹配 0/6。复核数值请使用 P3 同版本，跨环境差异须单独记录。120 帧离线接口对拍两端均通过。


---

> **2026-12-21 FSM 接入说明**：本目录为 `04-部署/交付包/AS2W-v453-F160-SIM_ONLY-r1/` 的文档副本（原样）；FSM 侧接入、测试、风险与结论见 `docs/f160-stair-20261221.md` 与 `policies/f160_v453/PROVENANCE.md`。权重与 golden 在 `policies/f160_v453/`。

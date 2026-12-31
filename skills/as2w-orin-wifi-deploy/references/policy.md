# 目标策略与 A/B 切换

## sdk-deploy 中的新权重

先执行 `python -B manage.py list` 和 `python -B manage.py show model_2250`。按仓库 docs/TASKS.md 准备 `weights/custom/<id>/{policy.onnx,deploy.yaml,contract.json}`，用 `python -B manage.py register-flat <id>` 注册同合同平地候选。这个流程只产生本机仿真候选。不同驱动、历史长度或观测排列都需要独立适配器。实际运行时权重看任务表和对应版本的 net.py，例如滑行读取 glide_d.onnx 的 issued，不能以旧模型名或任意输出代替。

下文只适用于本地资料库中的旧夹具。不能用 r01 的 HOLD 否定另一个已建立独立合同的版本，也不能由同一 ONNX 推断另一个版本已验收。r08 请先看 [部署版本](field.md)。

## 先确定要测的包

记下 `policy_id`、训练 run、PT/导出编号、PT 和 ONNX 的完整 SHA256、导出记录、`actual_runtime_flags`、部署参数、映射与起身轨迹指纹。名称相近不表示同一版本。工作站 `04-部署/H3D2251-Orin-AB-r01` 是冻结回放夹具。`model_2250.pt` 对应 `eval_02251/exported/policy.onnx`，文件 SHA256 为 `86072186e56beaeb964f182f3492f741b4ddad2e09608400c17f4a53272234d0`。其 `H3-SIM-r01` 合同明确仅仿真。三个标志的任一个不许可实机就保持 HOLD，不能改 JSON 强行过门。

```powershell
$B = Join-Path $D 'H3D2251-Orin-AB-r01'
python -B "$S\scripts\check_policy.py" "$B"
$contractCode = $LASTEXITCODE
python -B "$S\scripts\replay_ab.py" "$R"
$simCode = $LASTEXITCODE
```

本例预期为 3 和 0。回放只跑固定 r01 的 9 项单测、1440 条策略输入和种子 101–106 的 6 局闭环。只写标准输出，保留原始数值，不用 PowerShell 表格四舍五入作判据。不是新策略验收。仿真调用链在 `ab_core.py`、`sim_ab.py`、`shadow.py` 和 `test_ab.py`。原 `START_AB.cmd` 为仿真，`shadow` 参数是早期工作站有线只读入口。

旧 H3 的暂存助手为 `python -B "$S\scripts\stage.py" "$Candidate" "$Manifest" --manifest-sha256 "$Digest"`。清单是经独立核对的相对路径到完整 SHA256 映射，先审查所有文件，排除私钥、站点和现场记录。默认只列计划。仅在本次要求暂存且无 HOLD 时才加 `--upload`。默认使用本机密钥，只有明确要求交互式认证时才加 `--password`，不把密码放在参数中。上传到新建的 `~/as2w_stage/` 子目录，逐文件回读核验，不覆盖、不启动。该助手不适用于 r08。

旧 r03 现场证据用 `python -B "$S\scripts\field_evidence.py" "$E"`。输入为同一会话目录的 remote.log、dds.log、motion_switcher.log 和 sport.log。只作历史诊断，预期返回 3。r03 的只读桥、PS5 入口和有线探针不能代替 r08 原厂遥控器入口。

**更换权重**。H3 同格式包可执行 `python -B "$S\scripts\check_policy.py" "$Candidate" --pins "$Pins"`。Pins 是从独立归档或经核验发布清单提取的 JSON 对象，键为下面五条路径，值为各自 64 位小写十六进制 SHA256。不能从待检文件自算后当作受信基准。

- `contract.json`
- `model/params/deploy.yaml`
- `model/exported/policy.onnx`
- `unitree58_measured.map`
- `stand_trajectory_official.csv`

检查器限定 H3 的固定输入 `obs` float32 [1,560]、输出 `actions` float32 [1,16]、有序十拍历史、50 Hz、相同的 +1 映射和工厂轨迹。逐项比对 JSON 与 YAML，键顺序或数值类型差异也需核查。其他接口如 HIM342、默认 58 维、不同轨迹或不同参数文件布局，先做本版本适配与独立单测，禁止拼接、补零、复用旧回放或只替换 ONNX。没有这些文件的项目先找实际发布合同，不能制造放行文件。

## 坐标、历史与包装

- 查 `04-部署/硬件合同与映射/hardware_contract.md` 和 `08-髋符号事故标记/README.md`。当前映射 SHA256 为 `f33fcae4d72e353efdb3d9b727b131fa72965890b9c5f97be14b1d58c3de598c`。策略顺序为 FL、FR、RL、RR 每腿 hip/thigh/calf，再四轮。DDS 槽位依次 `3 4 5 0 1 2 9 10 11 6 7 8 13 12 15 14`。状态解码和目标写入分别核验全 +1。工厂站立最终 raw 髋角为 FL/RL −0.15、FR/RR +0.15 rad。旧起身带的髋转换只在 `ab_core.tape()` 读带时一次。不要再翻转测量或目标。
- 本例按项堆叠十拍，顺序为角速度、投影重力、三轴指令、12 个相对腿角、16 个相对速度、上一动作、航向误差、步相。使用训练定义的历史初始化、裁剪、缩放、相位和刹车状态。禁止加额外航向保持、轮速钳制或实机私有平滑。
- r01 起身参考腿 KP/KD 200/4、轮 0/0.5。策略参考三关节 40/2、40/2、60/3，轮 0/1，零速保持 20/1。动作腿缩放 0.25、轮缩放 8。训练指令域 vx [−1,3]、vy ±0.6 m/s、wz ±1.5 rad/s。训练域不作为现场速度许可。任何其他策略均从其合同重新生成运行参数。

## 待测策略需要重新生成的证据

新建独立版本，固定实际权重、依赖、参数、控制频率、地图和运行时开关。先做 PT→ONNX、工作站→Orin 同输入、实际 DDS raw 目标对拍。先核映射、头尾关节和历史，再做闭环。至少 6 个预登记种子，保留故障与最差例。按项目要求完成符号审计、固定回放、正式验收和适用的构建测试。不存在合格执行器或缺正式门证据时，只能做预演。

对比 A 起身首帧与测量差、终点姿态、B 前后两拍的逐轴 q/dq、KP/KD、轮速与轮刹、PD 请求及限幅。r01 在 6 个种子的 B 零指令首拍轮目标为 0，腿目标相对站姿仍最大跳约 0.125801 rad。记录跳变与实测误差两种口径，不能由零轮速、合成测试或某一项通过推断可接管。若需修改过渡，单独版本重跑，缺批准的接受标准时保持 HOLD。

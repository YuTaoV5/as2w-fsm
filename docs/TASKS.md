# 新增任务和改参数

## 哪个文件真正生效

| 范围 | 读取位置 | 修改后的验证 |
|---|---|---|
| 网页调试 | [config/debug.json](../config/debug.json) 或网页「速度」「按键」 | 关闭旧服务，重开本机网页试跑。速度数值是训练指令范围的百分比。wheel 是 FLAT 的四轮输出系数，独立于全速键 |
| 新平地权重 | `weights/custom/<id>/policy.onnx`、`deploy.yaml`、`contract.json` | 注册后在控制台「权重」手动选择。单学生仅用于模拟 |
| 固定任务索引 | [config/tasks/](../config/tasks/) | [src/registry.py](../src/registry.py) 检查 ID、路径、菜单和输出。实机状态转移还必须有对应代码 |
| 平地合同 | [config/releases/glide_r2/deploy.yaml](../config/releases/glide_r2/deploy.yaml) 与同目录 contract.json | deploy 必须严格等于 actual_runtime_flags。其他版本使用各自同名文件 |
| 双足、回落、翻转 | [config/policies/](../config/policies/) 的对应 deploy.yaml | 核对关节顺序、缩放、历史、推理和更新时序、进入与退出条件 |
| AnyMotion | [原包合同](../weights/anymotion10/contract.json)、每个模型目录、[am7.py](../src/overrides/am7_hw/am7.py) | 菜单和已核对权重集合必须一致。离线原型另在 [sim03](../src/overrides/sim03/) |
| 实机按键、摇杆与握手 | [fsm.py](../src/runtime/fsm.py) 的常量、decode、Machine.tick、flat_request | 实机默认包络为 0.70，单独 R1 为 1.0。摇杆死区 0.05。X 优先。配置页不会改这段代码 |
| 机载时序与保护 | [cadence.py](../src/runtime/cadence.py)、[handover.py](../src/runtime/handover.py)、[field_session.py](../src/runtime/field_session.py)，另查版本覆盖层 | 任何差异都需要新版本和独立证据，不能沿用原回执 |

## 用一个同合同模型练习注册

在仓库根执行。在示例中用已公开的 2250 验证目录和注册流程，实际新增时应提供来自同一次训练导出的真实三件套。

```powershell
New-Item -ItemType Directory -Path weights/custom/demo2250
Copy-Item weights/flat/exported/policy.onnx weights/custom/demo2250/
Copy-Item config/releases/sim03/deploy.yaml weights/custom/demo2250/
Copy-Item config/releases/sim03/contract.json weights/custom/demo2250/
python -B manage.py register-flat demo2250
python -B manage.py show demo2250
python -B manage.py console
```

注册会校验单文件 ONNX、float32、输入 obs[1,560]、输出 actions[1,16] 和运行合同。除 policy_id 外，配置必须与 sim03 平地适配器完全一致。校验后在该目录生成 `task.json` 和三个 SHA256。注册时拒绝覆盖；变更要使用新 ID。切换到新模型后在「模拟遥控器」验证 B、方向变化、全速、回站和异常路径。

## 新的动作类型

1. 先确定能否复用现有适配器。只比较观测总维度不够，还要核对历史排列、时间步、关节排序、正负号、轮速目标、增益、刹车及切换时的内部状态。16 轴状态解码与目标映射均为 +1。历史起身轨迹里髋符号的转换只适用于轨迹。
2. 新建独立离线版本，按 [rise.json](../config/tasks/rise.json) 记录任务的 id、driver、weights、config、input、output、entry、state 和 button。先扩展 registry 的驱动校验，再增加模型定义和推理包装。无法识别的 driver 应拒绝装配。
3. 在版本专用的 Machine 或扩展状态机里实现进入、执行、确认完成、超时、X 和退出。补充组合键冲突检查及菜单映射。新动作若使用不同子步频率，应单独核对调度器和反馈时效。
4. 在本地加入固定帧、单元测试、MuJoCo 闭环和回站回归。不能用通过 ONNX 对拍代替通过闭环运动测试。
5. 新版本单独配置 policy_id、合同、模型和文件清单，重新冻结系统。这里没有自动签发硬件 PASS 的命令。保留三个历史候选作为对照，不修改原有回执。

**新 landing 十动作尚未注册。** 54、7、55、8、56、9、43、20、90、78 涉及前足、后足和四足的多段路由。需要独立的路由适配器、基础过渡策略、目标段策略、参考数据、段间历史重置与回站测试。旧 AM7 是 Q2Q 单段协议，不能用替换同名 ONNX 的方式接入。

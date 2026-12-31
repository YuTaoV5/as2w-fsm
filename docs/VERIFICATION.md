# 2026-12-31 验证记录

## 来源与边界

本分支整理自工作站 `04-部署/Orin-FactoryRC-r08`、配套动作库及板端只读核对。保留机载文件字节，工作站组装、注册、启动和调试工具已按本仓库布局适配。板端已存在的 AM7 和工作站修订分别保存，见 [Orin 版本表](../orin/README.md)。本次归档没有接管实机、运行电机命令或替换机载部署。

## 本地可复核的结果

工作站环境为 Windows x64、CPython 3.13.2，依赖见 [requirements.txt](../requirements.txt)。可选 IDL 测试使用 Windows Cyclone DDS 11.1.1。详情和命令见 [入门指南](../QUICKSTART.md)。

| 范围 | 结果 | 判据 |
|---|---|---|
| `manage.py check` | 4 个版本、195 个工程指纹、71 项动作库文件、284 个运行依赖条目和 5 个 ORT 条目 | 发布文件、原始字节、状态和命令方向、资产、回执范围及模型菜单一致 |
| 项目离线测试 | 7/7 | 组装、入口参数核对、版本差异、归档内文件和链接、菜单、12 个活动 ONNX 接口 |
| 工作站指纹核对 | GLIDE-R2 57 项，AM7 两个版本各 59 项 | 这是工作站 validate 的检查项数，机载清单总文件数另计 |
| 控制台含仿真 | 9/9 | 六条路线为平地、全速、双足、DR199、AM100、停止，另有参数、历史回退、服务权限等测试 |
| 内存 IDL 回归 | 9/9 | 平地 608 帧，编码 588 帧，最大误差 7.33e-6 以内。DR199 527 帧，编码 507 帧，最大误差 7.48e-6 以内 |
| GLIDE-R2 闭环 | [3.5.0](evidence/closed_loop_6_mj350.json) 和 [4.0.1](evidence/closed_loop_6.json) 各 36/36 | 静止、前进、后退、左转、右转、弧线各 6 个种子。检查进入误差、方向、落地、无故障和最终 STAND |
| [sim03 七动作](evidence/am7_recorded.json) | 7/7 | 原包固定输入回放，检查观测、动作、原始目标、增益和回站。未在 Orin 上重放 |

GLIDE-R2 对应 `orin_release.json` 的 SHA256 为 `2ce956f880174d12b0324b798b96fc1317c701730f557364e2cc911c5117d8f1`，wide.xml 为 `e832e7c6edd6e5837e4904c19e6b8d085581c385042acb6c69acc3c7813fa5e7`。AM7 的动作索引为 `e445e92ae8f580b07327176677af5cc63c9780ec0432a72fbfc1809954f2f4bd`。每个结果 JSON 内保留本次工况和基线指纹。可选 f160 矩阵另需 `local/f160/world_f160.xml` 和 meshes，不属于此次验证。

## 哪个 MuJoCo 版本用于七动作

在同一个 sim03 上运行 `python -B build/releases/sim03/tests/am7_run.py --matrix wide`。固定 wide.xml、脚本、动作库和种子 101–106。原 FSM03 回放入口优先从工作站 `H3D2251-AB-Windows-runtime` 加载 MuJoCo 3.5.0。此分支用依赖文件显式指定该版本。

| 引擎和本次记录 | 094、096、097、100、101、103 | 104 右侧翻 | 合计 |
|---|---:|---:|---:|
| [3.5.0](evidence/am7_wide_mj350.json) | 36/36 | 6/6 | 42/42 |
| [4.0.1](evidence/am7_wide_mj401.json) | 36/36 | 0/6 | 36/42 |

4.0.1 的六次失败都在子步 512 触发 `Height guard`，从 AM_TRACK 进入 STOP。没有更换权重、选择种子或放宽门限。这里只测试指定场景下从站姿进入动作。行进后回站、不同等待时间和板端硬件候选都需要独立验证。

## 不可沿用的结论

- 原工作站记录 `ANYMOTION10_ORIN_ATTEMPT.md`（SHA256 `55948255799fc58e6c4bbf1e53a04f96918dee23f7010eba1a7bdee8ee20abac`）显示，2026-12-30 旧十动作 r1 的 clip 94 在板端 shim 验证时，obs、action、raw target 最大误差约 9.41e-3、9.93e-3、7.76e-2，未达到 1e-4。原因仍待验证。Windows 七条固定回放不能消除该差异。
- 七动作硬件候选与原包的高度检查和现场执行逻辑不同。原始模型、原包和候选文件保留各自状态。新 landing 十动作不在活动菜单。
- `field_receipt.json` 中的 PASS 只说明原候选的构建、指纹和离线证据。新工作站启动器和暂存器没有进行实机接管或激活验证。

# 从克隆到第一次本机回放

## 1. 取得正确分支

```powershell
git clone --single-branch --branch sdk-deploy https://github.com/YuTaoV5/as2w-fsm.git
cd as2w-fsm
git branch --show-current
python -B manage.py list
python -B manage.py show model_2250
python -B manage.py check
```

最后一步用标准库核对四份发布清单、模型文件、AnyMotion 完整索引和 Orin 依赖。若某个文件缺失或字节变化，先检查本地修改、换行转换和分支。不要通过改哈希消除错误。

## 2. 运行离线演示

以下用 PowerShell 和 Python 3.13。安装到独立环境，文件核对和网页仿真都不要求安装板端 DDS。

```powershell
py -3.13 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
python -c "import mujoco; print(mujoco.__version__)"  # 预期 3.5.0
python -B manage.py console
```

在 [本机页面](http://127.0.0.1:18732/) 选择「模拟遥控器 → B · 平地行走 → 运行本机仿真」。初始姿态、A 起身、B 进入、摇杆和 Y 回站由仿真器合成。首次使用没有现场日志是正常现象。要回放自己的日志，按组将文件放在 `local/logs/GLIDE-R2/trace_fsm-123.jsonl` 或 `local/logs/AM7/trace_am7-123.jsonl`。不要提交它们。

- [START_CONSOLE_LOCAL.cmd](START_CONSOLE_LOCAL.cmd) 使用当前 PATH 中的 Python，等价于本机模式。
- [START_CONSOLE.cmd](START_CONSOLE.cmd) 需要 [站点配置](orin/README.md)，只部署调试页面，读取板端日志。网页不发送 LowCmd。
- [配置入口](config/debug.json) 管理调试默认值。网页保存的用户版本另存，不会覆盖任何发布文件。修改默认值后重开服务。
- [新增模型或动作](docs/TASKS.md) 介绍新策略如何注册、配置和验证。

## 3. 跑哪套回归

| 命令 | 结果或用途 |
|---|---|
| `python -B manage.py test` | 校验合同，组装四个版本，检查 ONNX、工作站离线入口和网页 |
| `python -B manage.py test --sim` | 增加网页六条路线和 GLIDE-R2 六个工况的单种子 MuJoCo 验证 |
| `python -B manage.py test --idl` | 另需工作站版 `cyclonedds==11.1.1`。在内存中验证 9 项 GLIDE-R2 消息与切换逻辑，不初始化 DDS |
| `python -B manage.py prepare glide_r2` | 在 `build/releases/glide_r2/field` 组装原样机载文件 |
| `python -B build/releases/glide_r2/replay.py 6` | 准备后跑六种工况 × 六个种子，报告在同目录 `closed_loop_6.json` |
| `python -B manage.py prepare sim03` | 组装离线 AM7 入口和完整十模型库 |
| `python -B build/releases/sim03/tests/am7_run.py --matrix recorded` | 七个原包固定回放，对比观测、动作和目标 |
| `python -B build/releases/sim03/tests/am7_run.py --matrix wide` | 七动作站姿闭环，各 6 个种子。先确认 3.5.0，其他版本请单独记录 |
| `python -B manage.py bundle glide_r2` | 仅本机生成 Orin 归档，不联网、不解包、不启动 |
| `python -B workstation/field.py am7_board validate` | 离线检查对应现场版本。明确写出版本名 |

生成目录在 `build/`。可选 IDL 测试需要先在工作站虚拟环境运行 `python -m pip install cyclonedds==11.1.1`，测试会将 SDK2 Python 复制到 `local/windows-sdk/`。网页按任务生成 `console/catalog.json`。如果旧输出与新输入不一致，先把旧目录另存到仓库外以便追溯，再重新准备。现场程序与 Console 有单独的启动入口，不要双击带有 `START_FSM_R08_FSM03` 的硬件脚本做离线验证。

## 4. 不熟悉代码时的阅读顺序

1. [任务清单](config/tasks/) 选一个任务，读它的权重、输入输出和入口状态。
2. [fsm.py](src/runtime/fsm.py) 看 `Machine.tick` 与 `Machine.enter`。沿同名状态查 [policy.py](src/runtime/policy.py) 和 [net.py](src/runtime/net.py)。
3. [cadence.py](src/runtime/cadence.py) 和 [field_session.py](src/runtime/field_session.py) 解释接收、推理、发送和退出。AM7 另读 [增量文件](src/overrides/am7_hw/field_session.py)。
4. [Orin 目录和版本差异](orin/README.md) 解释同名策略为什么还要核对清单和入口文件哈希。

## 5. 给 Codex 安装部署技能

仓库内可直接阅读 [技能入口](skills/as2w-orin-wifi-deploy/SKILL.md)，不必安装。新工作站若要通过 `$as2w-orin-wifi-deploy` 调用，可在仓库根目录执行以下命令，再打开新会话。已有同名技能时先对比本地修订，不覆盖。

```powershell
$homeDir = if ($env:CODEX_HOME) { $env:CODEX_HOME } else { Join-Path $HOME '.codex' }
$parent = Join-Path $homeDir 'skills'
[void][IO.Directory]::CreateDirectory($parent)
$target = Join-Path $parent 'as2w-orin-wifi-deploy'
if (Test-Path -LiteralPath $target) { throw '请先核对已安装的版本' }
Copy-Item -LiteralPath skills/as2w-orin-wifi-deploy -Destination $target -Recurse
```

本机复盘和快照核对只需要 Python 标准库。装好 requirements.txt 后运行 `python -B tests/test_deploy_skill.py`，可离线测试两个 AM7 版本识别、网络身份与日志异常处理。无线连接另需 [私有站点配置](skills/as2w-orin-wifi-deploy/references/network.md)。原始 r06 启动器固定读取用户主目录下的 .codex/skills，应先确认安装位置。

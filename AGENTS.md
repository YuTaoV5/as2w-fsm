# 接手 SDK 部署分支

先看 [入门指南](QUICKSTART.md)，在仓库根执行 `python -B manage.py list` 和 `python -B manage.py check`。下面的路径均相对本分支根。不要从上一台工作站的盘符或 Orin 上复制一个同名文件就当成当前版本。

## 改动从哪开始

涉及无线部署、版本核验或现场日志时，先读 [as2w-orin-wifi-deploy](skills/as2w-orin-wifi-deploy/SKILL.md)。只查历史会话时直接用 `python -B skills/as2w-orin-wifi-deploy/scripts/trace_r08.py <本机JSONL路径>`，无需连接机器人。不要把日志中的动作回站与整场正常退出混为一项。

1. **查任务**。用 `python -B manage.py show <id>` 查活动模型和入口。任务登记在 [config/tasks](config/tasks/)，[registry](src/registry.py) 还会核对机载模型定义和菜单。新增同合同平地模型有 [可执行示例](docs/TASKS.md)。
2. **查版本**。先选 `glide_r2`、`sim03`、`am7_board` 或 `am7_hw`。[layout.lock.json](config/layout.lock.json) 中的 `profiles.<版本>.files` 将机载相对路径映射到仓库源文件。共享代码在 [runtime](src/runtime/)，不同文件在 [overrides](src/overrides/)。七动作两版同名且机载路径相同，必须核对 [清单哈希](orin/README.md)。
3. **查程序入口**。工作站 [field.py](workstation/field.py) 选择版本和核对主机。机载从 `field_session.py` 进入，沿 `cadence → handover → fsm → policy → net` 看代码。控制台与运动进程分离。修改 [debug.json](config/debug.json) 不会改变机载命令。
4. **改动与测试**。`build/` 是生成目录。保存候选时请创建独立版本和 policy_id，逐项核对训练实际参数、双向轴映射、推理输出、调度和故障路径。不要覆盖历史快照或自动生成 PASS。新增版本在 [project.py](src/project.py) 明确声明并补测试。提交前运行 `python -B manage.py test --sim`，保留输入标识、命令、模型和验收范围。

## 操作边界

- 默认只运行本地检查和离线仿真。每次可能引发实际运动的命令，都要先说明动作并获得现场当次明确同意。不得把硬件启动脚本、机载入口、模式释放或实机按键当作冒烟测试。
- 状态解码与目标映射是两个独立检查项，目前均为 16 轴 +1。部署 map 的 SHA256 是 `f33fcae4d72e353efdb3d9b727b131fa72965890b9c5f97be14b1d58c3de598c`。
- 发现缺文件、散列变化、合同不同或权限范围不符时停止装配，先查真实差异。实机入口、离线回放、接口对拍与实机动作验证分别记录。
- 不提交 `config/site.json`、登录凭据、主机信任文件、遥测、现场轨迹或用户调试档。保留 [第三方许可](licenses/)。不要上传原始工作站目录。

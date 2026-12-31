---
name: as2w-orin-wifi-deploy
description: "AS2-W 机载 Orin 无线部署与排障。用于 sdk-deploy / Orin-FactoryRC-r08 的 GLIDE-R2、FSM03、AnyMotion AM7、Unitree SDK2 Python、原厂遥控器 A/B、策略替换、SSH 核验、日志复盘与实机前检查。"
---

# AS2-W 无线部署与现场排障

工作站管理 SSH、文件和证据。Orin 本地推理、读取原厂遥控器，经 eth0 使用 DDS。优先读目标工作区的 AGENTS.md。按用户要求选择阶段，能离线完成时不连机器人。

## 先选对版本

| 用户需要 | 使用 | 容易混淆的地方 |
|---|---|---|
| 起身、平地、双足滑行、回落、DR199 | `glide_r2`，scope `fsm` | 旧 KD1 入口的 fsm.py 已漂移，不可用 |
| 七动作现场复盘 | `am7_board`，scope `am7` | 2026-12-31 最后核对的板端快照，不代表现在仍在运行 |
| 回趴后重载修复 | `am7_hw`，scope `am7` | 与板端同 policy_id、同目录，不同发布和入口哈希。复盘时只完成本地构建 |
| 网页、离线回放或新权重 | `sim03` 和仓库 `manage.py` | 控制台只调仿真与日志。旧十动作库、七动作菜单和新 landing 路由是三件事 |

## 常用路径

PowerShell 中令 `$S` 指向安装后的技能目录。直接在 sdk-deploy 仓库使用时也可设为 `$PWD\skills\as2w-orin-wifi-deploy`。以下操作只读本机或本机组装。

```powershell
$S = Join-Path $HOME '.codex\skills\as2w-orin-wifi-deploy'
$R = 'X:\Items\as2w-ultra'  # 本地资料库，可选
$D = Join-Path $R '04-部署'
$F = Join-Path $D 'Orin-FactoryRC-r08\FSM03_REAL'
# 以下在 as2w-fsm 的 sdk-deploy 根目录执行
python -B manage.py check
python -B workstation/field.py glide_r2 validate
python -B "$S\scripts\r08_snapshot.py" build/releases/glide_r2/field --expect glide_r2
```

- **部署或换版**先读 [版本指纹、目录、合同与控制权](references/field.md)。区分本地构建、暂存、已安装、板端只读、真实动作和退出。没有本次板端证据时，不以历史记录代替。
- **只查网络或板端版本**读 [WLAN、免密 SSH、主机固定与重启](references/network.md)。`wifi.py --offline` 只核本站配置和 known_hosts。普通握手不登录，`--inventory` 只读登录，不创建 DDS。
- **动作没响应、失能、断线、重载失败**先读 [现场故障与日志判据](references/incidents.md)。`trace_r08.py` 只解析一个本地 JSONL。报告最后选中动作、是否回站、写端是否关闭、故障和截断，各项分别判定。
- **新模型与历史 H3 包**读 [策略合同与 r01 回放](references/policy.md)。`check_policy.py`、`replay_ab.py`、`stage.py` 只适合旧 H3 布局。`field_evidence.py` 只接收 r03 四日志。不要套用这些脚本给 r08 做放行。
- 各命令分别记录退出码。0 仅说明当前范围检查完成，2 表示输入、执行或连接错误，3 表示存在阻断或需复核。日志分析不签发运动许可。

## 动作边界

任何可能触发模式释放、写端接管、电机运动、回切或请现场操作遥控器的步骤，都要先说明本次具体动作、影响、预期和停止方式，依项目规则取得当次明确同意。仅要求上传、审计、更新技能或“继续”不包含实机启动。独立物理急停与现场隔离由现场确认。SSH 断开、Ctrl+C、X 停发及软件退出均不能保证机械状态。不要自动重试接管或从失联前的状态恢复。

记录工作站时间、策略与发布哈希、当前软件版本、核验范围、结果及未解决项。没有证据的项目写“未核实”。不要公开私有站点、认证资料或原始现场日志。

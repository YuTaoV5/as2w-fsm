# AS2-W · SDK 部署

本分支管理 Windows 工作站、Orin 机载状态机、原厂遥控器、模型和离线验证。底层使用 Python FSM、Unitree SDK2 Python 与 Cyclone DDS，Orin 通过原生 ONNX Runtime 适配器推理。仿真主项目仍在 [main](https://github.com/YuTaoV5/as2w-fsm/tree/main)。

**第一次接手请看 [入门指南](QUICKSTART.md)**。先运行下面三条命令，均只读本机文件，不连接设备。清单工具需要 Python 3.10 或更新版本，完整回归环境使用 Python 3.13。使用普通 Git 克隆即可取得模型。

```bash
python -B manage.py list
python -B manage.py show glide_d
python -B manage.py check
```

## 直接找到要改的地方

| 我要做什么 | 从这里开始 |
|---|---|
| 找平地、双足、后空翻、七动作权重 | [权重目录和张量表](weights/README.md) · [现有任务](config/tasks/) |
| 新增一个同合同平地模型 | [新增任务与配置](docs/TASKS.md) · [注册逻辑](src/registry.py) |
| 调整网页的摇杆、70% 包络、按住全速、组合键 | [config/debug.json](config/debug.json) 或控制台。只对调试配置生效 |
| 理解实机按键和转移条件 | [fsm.py](src/runtime/fsm.py) · [七动作菜单](src/overrides/am7_hw/am7.py) · [配置索引](docs/TASKS.md) |
| 查观测、增益、限幅和动作映射 | [平地合同](config/releases/glide_r2/deploy.yaml) · [其他策略](config/policies/) · [policy.py](src/runtime/policy.py) |
| 查 DDS、发包节拍、状态校验 | [field_session.py](src/runtime/field_session.py) · [cadence.py](src/runtime/cadence.py) · [handover.py](src/runtime/handover.py) |
| 查看 Orin 的目录、依赖、部署与版本差异 | [机载说明](orin/README.md) · [目录锁](config/layout.lock.json) · [依赖锁](orin/dependencies.lock.json) |
| 给 agent 派任务 | [AGENTS.md](AGENTS.md) · [验收记录](docs/VERIFICATION.md) |
| 让 agent 核对部署版本、无线 SSH 或分析现场故障 | [as2w-orin-wifi-deploy 技能](skills/as2w-orin-wifi-deploy/SKILL.md) · [现场问题与日志判据](skills/as2w-orin-wifi-deploy/references/incidents.md) |

## 版本选择

| 名称 | 内容 | 可核对的来源 |
|---|---|---|
| `glide_r2` | 常规主线。四足、双足滑行、落回四足、DR199 | 工作站与 Orin 项目文件一致 |
| `am7_board` | Orin 七动作原样快照 | 板端清单 `0d25d981…` |
| `am7_hw` | 七动作工作站修订，补重载后反馈刷新 | 本地清单 `a79e9b58…`。与板端使用同一 policy_id，必须用清单区分 |
| `sim03` | 网页的离线 MuJoCo 基线和 AM7 回放 | `accepted_scopes=[]`。双足进入和回落逻辑与 GLIDE-R2 不同 |

```text
WAIT ─ A → GETUP → SETTLE → STAND
STAND ─ B → FLAT ─ Y → RETURN → STAND
STAND ─ L1+B → PREP → RISE → GLIDE ─ Y → 减速 → LAND → RETURN → STAND
FLAT ─ 翻转请求 → 自动回站 → 确认稳定 → FLIP → STAND
STAND ─ AM7 菜单 → AM_ENTRY → PREPARE → TRACK → RETURN → RECOVER → SETTLE → STAND
```

AM7 集成的是旧包 094、096、097、100、101、103、104。新 landing 十动作需要分段路由适配，尚未注册。请按 [requirements.txt](requirements.txt) 使用 MuJoCo 3.5.0 复现站姿七动作。4.0.1 下右侧翻 104 的 6 次回放都触发高度保护，见 [分版本记录](docs/VERIFICATION.md)。AM7 机载候选没有这项高度保护，另见 [板端差异](orin/README.md)。候选回执不能作为实机动作验收。

此仓库不携带登录凭据、私人 SSH 信任文件、现场日志或自动接管服务。硬件会话与普通调试彻底分开。涉及实际运动必须先说明具体动作并取得现场当次同意。原始依赖许可见 [licenses](licenses/) 和 [orin/vendor](orin/vendor/)。

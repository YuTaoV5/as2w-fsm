# r08 现场故障定位

先按单会话证据还原输入 → 选中动作 → 状态转移 → 写端退出。不要只看最后一条异常或终端文字。本文基于 2026-12-31 工作站 `04-部署/Orin-FactoryRC-r08/DEPLOYMENT_ISSUES_20261231.md`（SHA256 `7ed0d0d839e8f140b9496f5535f67f538fb2139bf10e7e1ada4a89ef34a94ed7`）、原 trace 和 [发布快照](https://github.com/YuTaoV5/as2w-fsm/tree/5cc1c48b378670661b73e50f8bef8fb00318187a)。数字均用于识别历史实现，不是给新策略的通用参数。

## 如何读日志

```powershell
python -B "$S\scripts\trace_r08.py" "$F\am7_hw\field_logs\orin_trace_am7-3407.jsonl"
python -B "$S\scripts\trace_r08.py" "$F\field_logs\orin_trace_fsm-6429.jsonl"
```

- `REVISION.runtime_sha256` 指向 orin_release.json。先与版本清单比较。原工作站日志在对应目录 field_logs，常见前缀 `orin_trace_fsm-`、`orin_trace_am7-`，板端一般没有 orin_。板端 ns 只用于同场时间差。日志有 NUL、坏行、尾部缺 TX_CLOSED、只有 TELEM 时，需与 board_*.log、uptime 和现场状态交叉验证。
- `returned_to_stand` 只表示 AM7_SELECT 之后依次观察到 AM_PREPARE、AM_TRACK、AM_RETURN、AM_RECOVER、SETTLE、STAND。它不证明动作质量、正常退控或任何其他版本通过。退出码 3 常见于历史故障、未识别版本或不完整证据。检查 HARD_STOP、ABORT、TX_CLOSED 的 fault、skipped、gap_peak_ms、log_dropped 和最后 KEY。跳过发布槽数与最大间隔是不同指标。
- 先分清 AGE、TTL、周期与射频丢失。r08 的发布槽 2 ms，普通策略 20 ms，AM 轨迹子步 5 ms。AGE=40 ms 约束反馈时效及特定发包间隔，TTL=100 ms 约束策略目标。新消息到达但 tick 未前进不算新鲜状态。链路丢失、状态过期、推理耗时和命令间隔分别查证。

## 常见现象和核查顺序

| 现象 | 查什么 |
|---|---|
| `runtime mismatch net.py` | 094307 首传案例为工作站 CRLF 与上传后 LF 不同。对比源、归档、远端原始字节，保存时明确行尾。若是旧 KD1 的 fsm.py，核对旧版漂移，不能只改指纹 |
| `state processing timeout` | 4286 在原厂释放后报 batch=1、29.34 ms。094714 采样最大 tick 前进间隔 21.12 ms，旧 AGE 20 ms 后修订为 40 ms。查 tick、batch、read_ms、state_age_ms 和调度，不能一律加超时 |
| WAIT 轮转、A 不起身、FOC loss | WAIT 的 A 新边沿要求就绪、中立、up>0.97、12 腿误差<0.2 且全部 16 轴速度绝对值<1。历史 dqw 达 7.66。r08 run_fsm 的 ramp 1 秒到 Kd 1，WAIT Kd 1。复盘 §3 的 3 与源码不符，旧 run_pose 另算。检查使能 mode、母线与故障。历史 43.0–43.5 V 对照 47.6–49.1 V，低电是待查因素，未证明唯一根因 |
| B 未进入 FLAT | 先看 GETUP 131 拍、SETTLE 和 STAND。核对 quiet、stable 各至少 15 拍、摇杆回中、完整松键后的单 B 新边沿。FLAT 默认 70%，仅单独 R1 使用全量训练指令。训练域不构成现场速度许可 |
| `ValueError('remote')` 或遥控中断 | 6429 在 FLAT 停发。当前 sdk_read 与 Feedback 对坏 RC 保留最近有效 keys/axes，记录 RC_LOST / RC_RECONNECT。首次无帧只容许 WAIT。保持值可能含非零命令，不能推断自动停车。GLIDE-R2 另有 rc_fresh 判定，AM7 主线程路径需单独看，不能从一条路径外推全部状态 |
| 组合键没触发、FLAT 翻转取消 | 旧 500 Hz ingest 会在两个策略拍之间清掉 chord。看 KEY、chord、arm、FLIP_GATE、FLIP_CANCEL。L1+B 与 L1+R1+Y 分别进入双足与 DR199 路径。FLAT 翻转必须先自动 Y、RETURN、STAND，再通过站稳门，失败不再执行。不能用菜单中的 AM094 代替 DR199 |
| RISE 不交接、Y 召不回 | 4070 旧版在 quiet/stable 联合门卡住。GLIDE-R2 要求连续直立至少 25 拍、覆盖 0.5 s 且 RISE 已过 1.2 s 保护。GLIDE 可直接接收 vx ±0.5 m/s、wz ±0.5 rad/s、vy=0。新鲜 Y 上升沿是**请求**，先减速，再观察 pending、block、后轮、rolling、rotation、posture、radio。连续满足 25 拍才 LAND → RETURN → STAND，10 s 可超时 |

## AM7 特有问题

- **范围和加载**。accepted_scopes、回执、上传后校验必须为 `am7`。运行清单含 am7.py、anymotion_preview.py。旧 `fsm` scope 或模拟 `[]` 会被拒绝。载入的是 094、096、097、100、101、103、104。十份模型存在不等于十项菜单都注册。见仓库 config/tasks/。
- **菜单**。STAND 满足稳定条件时命中组合即 WAIT_STAND，15 秒内须松键、回中、quiet 和 stable 各至少 15 拍且 resting，随后自动 COMMITTED，无第二次 A。**仅 FLAT 仍走 PICK**，保持 50 拍并有至少 15 拍可停状态，自动 Y 失败则取消。2423 的 PICK、CONFIRM 超时属于旧实现。AM_ENTRY、三个轨迹阶段和 AM_RECOVER 的当前机载逻辑先判 X，再屏蔽其他键和摇杆。旧现场版本、sim03 与机载菜单不同。不要让用户为排障随意试按。
- **传感与动作边界**。该现场 LowState 无可信基座高度，两个运动状态主题当时也无数据。存档机载候选未执行原包 Height guard，不能由此证明高度安全，不能把填充值当测量或作为新策略模板。096 录制峰 24.143 rad/s 与旧通用阈值 20 冲突。AM7 快照内 Feedback 和 snapshot 的通用阈值已为 60，静止、倾角和方向门另算。不得把此变更外推到 GLIDE-R2 或新动作。
- **重载**。Reserve 使用后会消耗对应 fresh 实例。回趴后代码只针对 am_last_clip 重载，不能假设所有用过的动作均已恢复。区分重复选择不可用与菜单没触发。修订版在 AM7_RELOAD 后刷新 Watch、重建 Feedback、重取 now/x 并记 AM7_RELOAD_FEEDBACK。核对新 tick、年龄、后续发布间隔及退出。该处 last_sent 会被重置，不能只凭 gap_peak_ms 判断重载期间发包连续。
- **精度与仿真**。原 AM10 r1 依赖包外 shim。094 板端同输入最大 obs/action/target 误差为 9.41e-3 / 9.93e-3 / 7.76e-2，未过 1e-4，原因未确定。sim03 站姿 wide 六种子在 MuJoCo 3.5.0 为 42/42，4.0.1 为 36/42，104 六次均在子步 512 触发 Height guard。另有 104 行进回站子步 504 负例。不可合并不同入口与引擎的成绩。

## 原始事件与二手摘要有出入时

| 本地 trace，SHA256 前缀 | 按实际事件归因 |
|---|---|
| 2398，e18232c12984 | 094、097 已回站。最后 AM7_SELECT 是 **103**，随后 KEY=2 即 L1，AM_RETURN 出现 motion interrupted。该场未选 096，复盘表 A6 的动作编号有误 |
| 3741，05c3d25c34cd | 100、094、097 回站，096 停在 AM_TRACK，末项 TELEM，无 TX_CLOSED。不能判定 096 完成或断言断电原因 |
| 3407，c0f2a404ab74 | 094、097、103、104、096 都有回站链。随后回趴，AM7_REPRONE_DONE 到 AM7_RELOAD 相隔 188.486 ms，WAIT 报 old state，state_age_ms=190.608。该场和 2398 的清单均为 dc9391b0…，不能当作后续板端版或修复版验收 |
| 5655，0ed44715bea1 | 100 回站，之后 X 中止。动作回站和写端退出分开报告 |

2026-12-31 14:23 的只读检查针对更早构建，14:50 有输入屏蔽版 FIELD_UPLOAD_OK，不能沿用先前检查。之后本地重载修复当时未上传。各次现场以新的身份核对和证据为准。

## 新 landing 十动作

资料库 `02-训练/项目/anymotion_landing_20261231/` 下的 54、7、55、8、56、9、43、20、90、78 为多段路由。核对 bank/manifest.json、frozen/assets/anymotion/release_v010.json、同名 base ONNX 与 reference/*.bin。过渡段使用基础策略，目标段使用 bank 权重，段间需切模型、重置历史和对齐参考。旧 AM7 为单段 Q2Q。即使 obs_hist[1,10,60]、goal[1,470] 和 action[1,16] 一致，也不能直接替换。该批在本次快照中未适配，仅按其原仿真范围处理。

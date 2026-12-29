# 旧版 AS2-W FSM 资料

以下为历史记录。当前主交付见 [README](README.md)。本页原有的根目录 `./run.sh` 命令请改用 `./run_legacy.sh`。新版本的启动方式、默认权重、单窗口流程与按键以主交付说明为准。

# AS2-W MuJoCo FSM（as2w-fsm）

> **2026-12-28 · 相机（AnyMotion 窗口）**　老 AnyMotion 窗口新增 `x` 键 / 手柄 `L3`（单按；R2+L3 仍预览）循环 **follow（默认 az315 第三人称位置跟随）→ chase（跟随机器人朝向）→ free（鼠标自由 + lookat 跟随）**；终端 `[view] camera -> …`。新 FSM 正常窗口 `C`/`L3` 切 chase↔free。

> **2026-12-28（最新）· 默认 `./run.sh` 已改为新 FSM 同进程/单窗口 AnyMotion 模式（`anymotion_single.py`，F 进入、F/Esc 返回；不再打开本老 FSM 窗口）；本老 FSM 窗口仍保留给 `--anymotion-menu` / `--legacy-as2w` 直达与历史证据。**
>
> **2026-12-28 · 新 FSM 默认 `./run.sh` 内建 AnyMotion 入口（F / R2+R3）**　新 FSM 默认窗口按键盘 `F` 或手柄 `R2+R3` → 自动打开本老 AS2-W AnyMotion 窗口（本页 `Y+1..104+Enter` / 手柄 R2+方向+L2/R3 提示原样；`--unified-pad`）；关闭本窗口会自动回到新 FSM。注意：在本老窗口里 `F` 仍是旧 sideflip；返回新 FSM 请直接关闭窗口。

> **2026-12-28 · 统一手柄层（R2=AnyMotion；新 FSM legacy 自动 `--unified-pad`）**　新 FSM `--legacy-as2w`/`--anymotion-menu` 会自动给本老 FSM 传 `--unified-pad`：基础 D-pad 与 L1/R1 在 legacy 窗口禁用（不再误触旧 jump/sit/twist/shake 或侧空翻/后空翻），**R2 层 AnyMotion 不变**（R2+←/→ 浏览、R2+↑/↓ 家族、R2+L2/R3 播放、R2+L3 预览、R2+□100 △82 ○70 L1 103 R1 94 直选）；R3=F160、△=getup、□=v449、PS=stop。**`./run.sh` 默认即统一层（`--unified-pad` 默认 ON）；要旧手柄空翻/D-pad 小动作请 `./run.sh --legacy-pad`**（R2 AnyMotion 层不变）。新 FSM 正常窗口 R2=安全锁定。详表见新 FSM `docs/gamepad-unified-20261228.md`。

> **2026-12-28 · 新 FSM 入口已集成 AnyMotion + 合一模型（legacy 模式）**　新 `unified_fsm` 的 `./run.sh --legacy-as2w` = 本老 FSM 窗口（v449/F160 合一模型 + AnyMotion 菜单）；`--anymotion-menu` = 直接 AnyMotion 窗口；`--anymotion 100,94,82` / `--list-anymotion` = 无窗口/列表。因 AnyMotion/v449/F160 必须老 1.25 ms 力矩 plant，新 FSM 正常 F160-native 模式保持不变，通过新入口转发到本老 FSM 运行。详见新 FSM `docs/legacy-as2w-anymotion-20261228.md`。

> **2026-12-28 · DualSense**　先按住 R2，用方向键左右选动作、上下换类别，再扣下 L2 确认。也可以按下右摇杆（R3）确认。单按 R3 仍切换 F160。[手柄操作与验证](eval/dualsense_l2_20261228/README.md)

> **2026-12-27 · 原版单机 FSM 已接入 AnyMotion，SIM_ONLY。** 在 P3 的 `/home/robot/as2w_fsm` 运行 `./run.sh --list-anymotion` 查看编号，`./run.sh --anymotion 100,94,82` 做无窗口连续回放。窗口内按 Y、编号、Enter。使用现有 FSM 的 AS2-W 和地图，不重置到参考首帧。详见[使用说明与复验结果](eval/anymotion_live_20261227/README.md)。下文提到的双机器人和独立入口属于早期方案。


> **2026-12-24 晚：GETUP 已换成 S8 统一起身（仅老 `as2w_fsm`；新 `unified_fsm` 未启用，见 docs）**
> - 老 FSM `1`/△ = GETUP → `GetUpS8`（`getup.hpp` SHA `2c1b443e…`；反馈控制器，不加载旧 getup 权重/ONNX；`s8_getup.py` ctypes + `s8_capi.cpp`/`getup.hpp`/`build_s8.sh`；自动 build `libs8.so`）。旧 `GetUp` v1.6 源码保留但不再注册；旧 getup 权重文件未删。
> - 老 FSM 原生 800 Hz（1.25 ms）Euler motor plant 上直接跑 S8：20 ms 外环 `tick` + 每物理子步 `torque(j,q,dq)` 写 `ctrl`（58% 力矩限幅/虚拟止挡/速度保护来自 getup.hpp）；HOLD(50/2) 稳定 2.0 s → FACTORY_STAND；最多重试 2 次；41 s STOP→阻尼；`0` PASSIVE 1.2 s 后仍自动 GETUP（现在走 S8）。
> - 实测（`eval/s8_getup_old_fsm_smoke.log`）：站定 GETUP 4.0 s → S8 HOLD (z .432, up .9999) → FS (z .4363, up .9999)，重复一致；PASSIVE 2.0 s（FOLD, z .2402）→ S8 HOLD stable 2.0 s (up 1.0, dev .178) → FS (z .4479, up 1.0)。
> - **新 `unified_fsm` 未装 S8**：F160 plant（27.5 kg、5 ms implicitfast/elliptic、armature/frictionloss）与 S8 验证 plant（老 AS2W 30.15 kg、1.25 ms Euler/pyramidal、无 armature/frictionloss）不一致；直接跑与 legacy 模型重播种均 `FOLD/STOP`，已回退（`unified_fsm` 保持 ctrl_200 版本、78 OK/0 FAIL、无 GETUP）。详见 `docs/s8-getup-integration-20261224.md`。
> - S8 仍 SIM_ONLY，**不能放行真机**（1.8 kN 接触尖峰、14.3 rad/s 腿速、部分滚背）。

> **2026-12-21 晚（新，v2）**：独立 FSM 在 **`unified_fsm/`**：**F160 原生环境资产 + 老 FSM 地形（原样：沙/泥/水/碎石/圆锥/障碍/旧石阶/全部楼梯/斜坡） + 双合一模型按键切换**：**v454 已按交付包重新部署（默认模型）**：`2`/□ = **v454 合一模型**（平地/转向/倒车/横移/零杆保持=v449 不变；上楼梯=F160 直连；满W→vx0.60；42+mem4；wheel kd1）；`v`/△ = **F160 直连**（v453；vx0.45；wheel kd2）；老 v449 仅 `--model v449`（legacy；满W1.2+旧石阶）；**手柄不用 R3**：`□`=v454、`△`=F160、`○`=站定、`×`=松杆、`Select`=被动、`Start`=重置、`L1/R1`=lane；`8` 站定、`0` 被动、`R`/lane 回 READY。入口 `unified_fsm/run.sh`；**不依赖本老 FSM**；见 [`unified_fsm/README.md`](unified_fsm/README.md) 与 [`docs/unified-fsm-f160-native-20261221.md`](docs/unified-fsm-f160-native-20261221.md)。
> **手柄**：新 FSM 的 `unified_fsm/gamepad.py` 不含 R3/L3 绑定（△=F160、□=v449、○=站定、×=松杆、Select=被动、Start=重置、L1/R1=上/下一 lane）；**老 FSM（legacy）**里的 `R3`=F160 映射保持原样（若用老 FSM 且手柄无 R3，请用新 FSM 或键盘 `v`）。
> 本 README 以下关于老 FSM 里 F160 的章节保留为 **legacy**（老 Y23 机器人/老世界里的 F160 实验）。


轮足机器人 **AS2-W** 的 MuJoCo 仿真 FSM 演示平台：统一世界地图（实验室楼梯 / 台阶 B、C / 旧石阶 / 碎石路 / 圆锥 / 沙水泥 / 障碍测试带）+ 平地策略 **Y23 v449**（L28/D6 权重 + 楼梯前轮减速入口 + soft-gate）+ 后空翻 / 侧空翻 / 特技 + 2026-12-18 新增：**宽踏面楼梯**（5 级×0.16 m、踏面 0.70 m、宽 2.0 m）与**长楼梯**（9 级×0.15 m、踏面 0.30 m、宽 1.6 m）+ **v453 F160 上楼策略（2026-12-21，SIM_ONLY）**（lab/宽踏面/长楼梯自动上楼停顶）+ DualSense 手柄与键盘控制 + 运动日志 / 验收脚本。

> 代码仓库：<https://github.com/YuTaoV5/as2w-fsm>（public；2026-12-16 整理版；**FSM 按原本体配置**（世界地图 + 我们的 Y23 机器人 + 原 FSM 环境/增益：楼梯/空翻/特技等全部保留）；**官方 AnyMotion 104 动作独立脚本** `anymotion.py` / `run_anymotion.sh`（官方场景/机器人/环境；**长程：播完不回起点、位置累积**）；Stunt42 已全部移除；官方 mjlab 配置/资产包见 `official_mjlab/README.md`；全局统一迁移已尝试并在验收门失败后**停止/回退**（`unify-official-mjlab` 分支归档；见 `docs/global-unify-migrate-status-20261216.md` 与 `docs/fsm-original-anymotion-split-20261216.md`）；**v453 F160 上楼策略（2026-12-21，342 obs/16 act，SIM_ONLY）**已接入 `F160STAIR` 自动接管 lab/宽踏面/长楼梯（停顶 `FACTORY_STAND`）；flightB（F160 不稳）、flightC（24 cm）、旧石阶仍 v449；`--no-f160` 回退）
> **SIM_ONLY**：本仓库是仿真侧代码与数据；真机动作必须按现场许可另行执行，仿真通过 ≠ 实机可用。
> 本页顶部为**当前状态**；「历史记录」按时间追加（2026-12-08 起），其中旧文件名/路径按当时布局，当前布局以本页为准。

## 快速开始（当前状态 2026-12-16）

### 运行环境
- Linux（P3 机：`robot@<P3-IP>`，venv `/home/robot/venvs/mujoco`，mujoco 3.2.3 / numpy / onnxruntime / onnx）
- 图形：X11 `DISPLAY=:1`（`run.sh` 自动检测并关 DPMS）；无窗口可用 `--headless`
- 手柄：DualSense（USB），纯 Python 读 `/dev/input/event*`（无需 ROS / evdev 包）
- 安装依赖：`pip install -r requirements.txt`（视频导出另需 `imageio[ffmpeg]`）

### 启动
```bash
# 1) FSM（原本体配置：世界地图 + 我们的 Y23 机器人 + 原 FSM 环境/增益）
./run.sh

# 指定平地策略（默认 v449；可回退）
./run.sh --flat-policy v448      # 或 v447 / v446 / v441 / v439 / v398 / y22 / y21 / old

# 无窗口脚本模式（示例：走近 1.0 m/s → 后空翻 → 侧空翻）
./run.sh --headless --cmd 0.6,0,0 --script "FACTORY_STAND:0.5,FLATWALK:2,BACKFLIP:3,SIDEFLIP:3,FACTORY_STAND:3"

# 2) 官方 AnyMotion 独立脚本（104 动作；官方场景/机器人/环境；播完不回起点、位置累积长程）
./run_anymotion.sh                          # 窗口 + 键盘/手柄（等输入）
./run_anymotion.sh --all --loop             # 104 全循环长程（窗口）
./run_anymotion.sh --clips 100,2,103 --cycles 3
./run_anymotion.sh --all --headless --out /tmp/any.csv --compare eval/anymotion/official_skills.csv
./run_anymotion.sh --list
```
同步到 P3：把**整个仓库**放到 `/home/robot/as2w_fsm`（入口：`run.sh` / `as2w_fsm.py` 与 `run_anymotion.sh` / `anymotion.py`；`flat/`、`policies/`、`assets/` 用相对路径引用）。

### 官方 mjlab 配置/资产包 + 统一迁移结论（2026-12-16 晚更新）

- **统一迁移已停止/回退**：`unify-official-mjlab` 分支（`4126963` 归档）验证了统一模型/Sim/AnyMotion/翻旋转重调；AnyMotion 104/104、平地低中速、空翻/侧空翻/SPIN/FS/GETUP 通过，但 **v449 楼梯/入口/旧石阶/慢速爬楼与 STUNT 2/4/5/6/8/11 未过验收门**；诊断确认是 primitive 碰撞机器人 + 训练合同失配（需按新合同重训，非调参可解）。按用户决定：**FSM 回归原本体配置；官方 AnyMotion 单独脚本（长程、不回起点）** → 当前 `main`/P3 即该方案，详见 [`docs/fsm-original-anymotion-split-20261216.md`](docs/fsm-original-anymotion-split-20261216.md)。
- **迁移记录/证据**：`docs/global-unify-migrate-status-20261216.md`、`eval/migration_20261216/`、`docs/global-unify-mjlab-plan-20261216.md`（方案，未采用）。
- **官方包（迁移前冻结基线，SHA 不变）**：`official_mjlab/`（`README.md`、`official_mjlab.json` 约 74 KB、`robot_as2w_official.xml`、`provenance.json`、`SHA256SUMS` 139 条）+ `dist/as2w-official-mjlab-20261216.tar.gz`（42.3 MB / 166 文件，SHA-256 `24dcb052bd795ff11d1f35c790b206d9aa2b4eb7e5120d25d2e63d91c1ca8053`）；`python tools/pack_official_mjlab.py` 确定性重建（`--no-archive` 只生成元数据）。AnyMotion 独立脚本直接用 `assets/anymotion/scene.xml`（3.2.3 回退 `scene_323.xml`），不依赖组合模型。

### 当前默认与开关（FSM 原配置）
| 项 | 默认 | 说明 |
|---|---|---|
| 地图模型 | **`flat/as2w_scene.xml`** | 唯一世界地图 + 我们的 Y23 机器人（原 FSM 本体配置）；**2026-12-18 新增宽踏面楼梯（y=-10.2）与长楼梯（y=-5.2）**（见下方"新增楼梯"节；只作手动/按键模型测试场景，无自动识别）；`flat/as2w_scene_any.xml`/`make_any_scene.py` 为双合同历史产物，已不再默认使用；官方统一模型仅在归档分支 |
| `--flat-policy` | **v449** | L28/D6 权重 + 前轮减速入口 + 起始滚动门控 + 软入口门控（`v449-L28-D6 soft-gate`）；包内 `UNEVALUATED`，仅本机联调 |
| 速度包络 | vx **+1.2 / −0.8**，vy **±0.4**，wz **±0.8** | 满摇杆/满键即满能力；L2 慢速 ×0.4；`R2`/`L3` 在 FSM 中不使用；`R3`=合一模型 F160（AnyMotion 组合键在独立脚本） |
| 航向辅助 | 关 | v441..v449 按包内合同跑 raw graph；`--heading-assist` 可开（v398 默认开） |
| 场景/楼梯自动辅助 | **无（2026-12-21 晚全部移除）** | 不再有 approach 对正/居中、楼梯/地形自动识别、自动接管、顶/平台检测、世界坐标门控。状态机只用本体可观测：IMU、关节 q/dq、轮-世界接触法向力（摆腿限制）、摇杆/按键、时间、进入模型瞬间 yaw（F160 航向保持）。楼梯=用户按键切模型 + 摇杆手动走 |
| **合一模型切换（2026-12-21 晚）** | **v449 / v453 F160**（`policies/f160_v453/`） | `2`/`□` = **v449 合一模型**（平地/转向/倒车/坡/楼梯；342+mem4）；`v`/`R3` = **F160 合一模型**（上楼/直行；342 obs；kp55/kd2；30 拍 settle；机身 yaw 航向保持；**满 W→F160 vx 0.60**；**F160WALK 默认 native 物理档 5 ms implicitfast/elliptic/impratio10，离开恢复 FSM 1.25 ms；`--f160-plant fsm` 对照**）；直接切换、无自动切换；`--no-f160` 关闭 F160 模型；`--no-f160-heading-hold`；F160 无零杆停车/不能倒车转向横移（到顶按 8 站定或 2 切 v449） |
| 手柄高速抖动过滤 | 开 | `|vx|≥0.6` 时忽略 `|vy|<0.2`、`|wz|<0.12`（`--no-input-filter` 关闭） |
| 空翻 | 先刹停 → FACTORY_STAND 0.2 s → 起跳 | 走/滑行中按 L1/R1 也可以；连续按进入队列（≤5）；落地站定后才交回 FACTORY_STAND |
| 倾倒保护 | 开 | 平地/站立倾倒 → PASSIVE（空翻/起身/SPIN 期间豁免） |
| AnyMotion | **独立脚本** `anymotion.py` / `run_anymotion.sh` | 官方场景/机器人/环境；104 动作；长程：播完不回起点、位置累积；不在 FSM 内（见下方 AnyMotion 节） |

### 按键与手柄（FSM）
- **键盘（焦点在终端，无需回车）**：`W/S` vx、`A/D` vy、`Q/E` wz（可组合）；`空格`停、`0`被动、`1`起身、`2`=合一模型 v449、`v`=合一模型 F160（前推直行/上楼；8 站定）、`3/4/5/9`坐/摇/扭/跳、`7`轮换特技、`6`后空翻、`t`旋转、`f`侧空翻、`j..p`特技 11 项、`8`官方站姿、`R`重置、`L`日志、`C`力矩配色；鼠标左键拖 = 转视角。
- **手柄（DualSense 自动识别）**：左摇杆走（满=+1.2/−0.8，vy ±0.4）、右摇杆转（±0.8）、`L2` 慢速、`X` 停、`O` 站（行走中会先刹停再站）、`△` 起身、`□`=合一模型 v449、`R3`=合一模型 F160、`L1` 侧空翻、`R1` 后空翻、方向键 ↑跳 ↓坐 ←扭 →摇、`Select` 被动、`Start` 重置、`PS` 停；`--no-gamepad`、`--gamepad-dev`、`--gamepad-test`、`--gamepad-debug`。
- 空翻进行中的 O/□/△/特技请求会被忽略（PASSIVE/`reset` 立即生效）。**模型切换直接生效**：`2`↔`v` 可随时切（行走中也不瞬移腿；v449→F160 实测稳）；F160 到顶/要停请按 `8` 站定（平台实测稳）或 `2` 切 v449（零杆会停）。
- **AnyMotion 组合键**在独立脚本里：`./run_anymotion.sh`（键盘/手柄组合键见下方 AnyMotion 节）。

### 官方 AnyMotion 104 动作：独立脚本 `anymotion.py` / `run_anymotion.sh`（2026-12-16 晚；长程不回起点）

**高动态动作模仿库**：每个技能 = 一段 1–4 s 的固定动作（从某姿态起、完成翻转/跳跃/换姿态、落到某姿态；不是连续行走/遥控）。**104 个全部通过官方 strict**（全程跟踪、旋转、位移、姿态，不是只看末态），因此全部保留。

> **Stunt42 已全部移除（2026-12-16）**：此前只按"末态稳定 / 交付包 functional"留下 6 个，但中间动作（翻转/跟踪）并不达标，不能当技能库；42 个原始权重的复现记录仅存档于 `eval/stunt_mimic/`，FSM/AnyMotion 脚本不再加载任何 Stunt42 权重。

姿态字母：`Q`=四足（四轮蹲伏）、`H`=后腿站立（后轮着地、前腿抬起）、`F`=前腿倒立（前轮着地、后腿抬起）；`Q2Q_back360` = 四足起、后翻 360°、回四足；`F2H` = 前腿倒立 → 后腿站立。

**家族（104 个）**：pitch 35（前后空翻 180–810°）、twist 18（空翻+转体 180°）、roll 18（左/右侧滚 360°）、jump 27（原地跳 + yaw 180°/360°）、transition 6（F2H/F2Q/H2F/H2Q/Q2F/Q2H）；完整编号见 `./run_anymotion.sh --list` / `assets/anymotion/clips.json`。

**为什么独立**：AnyMotion 训练于**官方 mjlab AS2-W 机器人/环境**（官方 `robot/*` primitive 碰撞/armature/affine PD/PMSM、5 ms implicitfast、接触 0.015、µ=1.0）；FSM 是**我们自己的机器人/环境**（Y23 STL 网格机器人、1.25 ms Euler、FS/GETUP kp200/4、v449 kp55/2 等）。强行统一会改掉已验收行为（楼梯 46 项失败等，见迁移状态）。所以：**FSM 保持原配置；AnyMotion 在官方场景/机器人/环境单独跑**（`assets/anymotion/scene.xml`；mujoco 3.2.3 自动回退 `scene_323.xml` 兼容副本，物理/语义等价、104/104 strict 一致）。

**长程（用户要求：不要播完回原位置）**
- 播完**不回起点、不 park、不重置**；机器人停在 clip 结束位置；全部播完/退出后也留在终点（不会自动回起点；只有显式 `R`/Start 或 `--start` 才回）。
- **位置累积**：下一个 clip 以**当前机器人位置**为锚点（`anchor = 当前 root xy`；第一个 clip 用 `--start`，默认 (0,0)），把该 clip reference 第 0 帧姿态放到锚点上再播；每个 clip 的 strict 仍相对自己的锚点计算（104 个动作的 strict 语义不变）。官方场景是无限平面，长程不会碰边界/障碍。
- **长程调用**：`--all`（1..104）、`--loop`（整段队列循环；单动作=重复该动作）、`--clips 100,2,103`、`--cycles N`（序列重复 N 轮）、`--duration SEC`（按仿真时间限时）、交互队列（≤256）、`a` 全队列、`r` 重放、`n/p` 上一下一、`f` 下一家族、`s` 停止并清空（留原地）。
- **窗口交互**（`./run_anymotion.sh`）：终端/窗口按键：数字+回车=播放/排队（1–104）；`a`=全队列；`z`=循环；`r`=重放；`n/p`=上一下一；`f`=下一家族；`s`=停止并清空（留原地）；空格=暂停；`R`=显式回起点（仅终端大写）；`?`=列表；`q`/Esc=退出。
- **手柄**（DualSense 自动识别）：`R2+□△○×L1R1` = 直选 6 个代表（`#2 F2F_back360`、`#100 Q2Q_jump`、`#103 Q2Q_left360`、`#1 F2F_back180_twist180_approx`、`#3 F2F_back720`、`#96 Q2Q_back720`）；`R2+←/→` 上一下一；`R2+↑/↓` 上/下一家族；`R2+R3`/`R3` 重放；`R2+L3`/`L3` 列表；`L2+R3` 循环；`X`/`PS`/`Select` 停止并清空（留原地）；`Start` 显式回起点。
- **无窗口批量**：`./run_anymotion.sh --all --headless --out /tmp/any.csv --compare eval/anymotion/official_skills.csv`；`--all --cycles 10 --headless`（1040 clip 长程）；`--all --loop --duration 300 --headless`；`--quiet`。
- **验证（2026-12-16 P3，证据 `eval/fsm_anymotion_split_20261216/`）**：`tests/test_anymotion_long.py` 通过——逻辑/按键/手柄；4 clip×2 轮位置承接（8/8 strict、`anchor[i]=end[i-1]`）；`#59 H2Q`×5 漂移 **+0.96 m**（无复位）；**104 全序列 strict 104/104、与官方表 104/104 一致、锚点逐 clip 承接、路径 ~50.2 m**；窗口 smoke（DualSense ok；`#100` 锚点 (0,0)→(+0.03,0)，`#2` 锚点 (+0.03,0)→(−0.05,0)）。注：104 全序列净位移近似相消（终点 ~(+0.07,+0.03)），但每个 clip 都从上一终点起播、**没有回起点**；想持续移动用 `--clips <有净位移动作> --cycles N` 或 `--all --loop`。Stop 当前动作时机器人留在原地（可能在中途姿态）；下一个 clip 会以该位置为锚点重置到 reference 第 0 帧姿态（strict 语义不变）。
- **历史**：AnyMotion 曾以双合同方式并入 FSM 世界/窗口（`fe16cae`）并进入全局统一迁移（`unify-official-mjlab`）；2026-12-16 晚按用户决定改为独立脚本，in-world 代码/测试保留在 git 历史与归档分支；`tools/anymotion_run.py` 仍保留为官方场景批量复验工具（单条/`--all`/`--compare`）。

### 新增楼梯（2026-12-18：宽踏面 + 长楼梯）

世界地图 `flat/as2w_scene.xml` 新增两组楼梯（`python flat/make_world.py` 确定性重生成；geoms 249→267，旧 geom 未改）：

| 名称 / body | 位置（+x 上行） | 级数 / 踏面 / 踢面 | 宽度 | 顶高 / 平台 / 下坡 | 颜色 / 相机 |
|---|---|---|---|---|---|
| **宽踏面楼梯** `wide_stair` | 梯段 x 2.5→6.0；平台 6.0→6.8；坡 6.8→9.8；**y=-10.2**（y -11.2..-9.2） | 5 级；踏面 **0.70 m**；踢面 **0.16 m**（0.16/0.32/0.48/0.64/0.80） | **2.0 m** | 顶 0.80 m（base z≈1.25）；平台 0.8 m；下坡 3.0 m（14.93°） | 青绿；`overview_wide_stair` |
| **长楼梯** `long_stair` | 梯段 x -4.2→-1.5；平台 -1.5→-0.7；坡 -0.7→3.3；**y=-5.2**（y -6.0..-4.4） | **9 级**；踏面 **0.30 m**；踢面 **0.15 m**（0.15…1.35） | **1.6 m** | 顶 **1.35 m**（base z≈1.72..1.80）；平台 0.8 m；下坡 4.0 m（18.64°） | 品红；`overview_long_stair` |

- 两组尺寸都在 P3 楼梯专家训练包络内（riser 0.10–0.20 m、tread 0.30–0.90 m、宽 1.6–4.0 m、n 2–9）；对比：lab 楼梯宽 1.2 m / 旧石阶 30 cm 在包络外。
- **无自动楼梯辅助（2026-12-21 晚全部移除）**：新楼梯与所有楼梯一样，只作手动/按键模型测试：`2`=v449、`v`=F160（键控 + 摇杆）；无自动对正/居中/识别/停顶；P3 专家包仍未接入（`--p3-stair*` 不存在）。新楼梯尺寸/位置/探针见 `eval/world_wide_long_stairs_20261218/`。
- 手动起步建议：宽踏面从 x≈1.5、y=-10.2（第一级前 1.0 m）；长楼梯从 x≈-4.7..-4.4、y=-5.2 沿 flightB(y=-2)/flightC(y=-6.2) 之间通道进入（x=-5.2 即 1.0 m 前，P3 探针会漂出 1.6 m 梯段）。
- 验证（P3，`eval/world_wide_long_stairs_20261218/`）：`tests/probe_new_stairs.py` 精确 AABB **无重叠**（宽踏面 y 边到翻转空地 (6,-8) 净距 1.0 m；长楼梯 x 到 flightC 坡道 1.30 m）；P3 专家独立探针（未接入）**宽踏面 3/3 到顶**（9.9–12.1 s，up_min 0.93–0.94）、**长楼梯 2/2 到顶**（x0=-4.7/-4.4，4.8–6.2 s，up_min 0.84–0.89）；FSM 新场景回归：`test_stair_assist` **53 OK/0 FAIL**、`test_flip_chain` **17 OK+1 故意 PASSIVE**、`verify_v441` 与基线一致。详见 `docs/world-wide-long-stairs-20261218.md`。

### 合一模型：按键切换 v449 / F160（2026-12-21 晚；无场景自动逻辑）

> 上游 `origin/codex/cpro-remote-deploy`（CPRO 1216v3「五合一」遥控状态机，策略 5 = v449 L28+D6「楼梯/斜坡合一」）给出「合一模型」= 一个模型承担一类行走、由按键/遥控在多个可控模型间切换的思路。本仓库按用户"**严格不允许 approach 对正/居中、自动识别场景等非本体可观测的东西放入状态机**"的要求，**删除全部场景/几何感知状态逻辑**，把 F160 作为**新的第二个合一模型**并入，**直接按键切换**。

### 合一模型：按键切换 v449 / F160（2026-12-21 晚；无场景自动逻辑）

> **2026-12-21 晚二次诊断更新（现行）**：用户指出"纯 F160 上楼很强、trot 有步态，FSM 里效果不好"→ 找到并修复：
> ① `F160Walk._wheel_loads` 只数 body 0 的轮接触，漏掉 FSM 世界**静态子体**上的 lab/flightB/C/wide/long 台阶 → 台阶上 load≈0 → 摆腿软限位对四腿常开 → trot 退化（修复：轮 vs 所有非机器人地形体）；
> ② F160 训练/评测物理是 5 ms implicitfast+elliptic+impratio10，FSM 默认 1.25 ms Euler+pyramidal+impratio1 → 消融仅切这四项，四轮同时失载 .78→.21（native .24–.44）、trot 恢复，flightC 从难上变可上 → **F160WALK 默认 F160 物理档，离开恢复 FSM 档（`--f160-plant fsm` 对照）**；
> ③ 满 W 由 0.45 改 **0.60**（交付评测扫速 0.30–0.65 内；高于训练楼梯 0.30–0.45，属手动外推）→ lab ±10° / flightC 更稳。
> 修复后 `tests/test_unified_models.py` **24 OK / 0 FAIL**；F160 键 v+W→8 可上 **lab（0/±10°）/wide（0/+10°）/long（0/+10°）/flightB/flightC**（flightC 4 起点 × 5.8–7.0 s 全 FS 落平台；**long yaw−10° 仍弱**）；F160 平地 W3s dx +1.54、零杆 +1.30、反向钳 0 仍 +0.76（up_min .69 不倒）、wz/vy 无效；v449 原始行为不变；未改 FSM 机器人质量/碰撞/摩擦/增益（仅 model.opt）。详见 **`docs/f160-fsm-gap-analysis-20261221.md`**、`eval/unified_models_20261221/`（`diag_*`、`probe_native060_timing_sweep.log`）。**SIM_ONLY；无自动对正/停顶；F160 不能倒车/转向/横移/零杆停车；flightC 按 8 时机敏感（~5.8–7.0 s）；`jam_brake` 未实现；未上真机。**

- **两个合一模型（都由摇杆驱动，只由按键选择）**：
  - `2` / `□` → **v449 合一模型**（`FLATWALK`；原默认：342 obs + memory 4；平地/转向/倒车/坡/楼梯；原始图、无外置 heading assist）。
  - `v` / `R3` → **F160 合一模型**（`F160WALK`；v453 F160 m160；342 obs / 16 act；kp55/kd2 腿、轮 kd2；30 拍零指令 settle；**只取 stick vx≥0 → F160 vx 0..0.60**（满 W=0.60；0.60 在评测扫速 0.30–0.65 内、高于训练楼梯 0.30–0.45）；vy/wz 不送 F160；航向保持只用机身 yaw 相对进入模型瞬间 yaw：`wz=clip(1.0*(ref−yaw),±0.6)`，`--no-f160-heading-hold` 可关；**默认 native 物理档 5 ms implicitfast/elliptic/impratio10，离开恢复 FSM 1.25 ms**，`--f160-plant fsm` 对照）。
- **已删除**：`_stair_info/_stair_context/_stair_assist`（approach 对正/居中/限速/stair_locked）、`_f160_stair_trigger`（自动 arm→刹车→FS→F160）、`F160STAIR`、`F160_KINDS/ENTRY/FIRST/TOP/TOL`、`zero_latch`（顶后保持）、`--no-stair-assist`、`--no-f160-auto`。`tests/test_unified_models.py::test_static_audit` 用 tokenize 断言禁用标识符全无、`FSM`/`F160Walk` 类内无 `base_pos/xpos/geom_xpos/geom_pos/qpos[:3]` → **OK**。保留的自动只有本体保护：零杆→FS（仅 v449 原行为）、翻转/站立前刹停（`stand_arm`，机身速度/姿态）、upright<0.53→PASSIVE、F160 合同 30 拍 settle。
- **F160 实测（P3，`eval/unified_models_20261221/`；`tests/test_unified_models.py` 21 OK / 0 FAIL）**：
  - 键 v + W → 到顶按 8（**修复后现行**）：**lab 3/3（yaw 0/±10°；end FS 2.32–2.37, z 1.04）、wide 2/2（5.76–5.77, z 1.25）、long 2/2（yaw 0/+10；−1.30/−1.32, z 1.80）、flightB 1/1（−8.12,−1.80,0.67 up_min .94）、flightC 2/2（x0 −10.5 d6.6 → −7.87,−6.01,0.76；−10.35 d6.2 → −8.25,−6.00,0.70；扫时 4 起点 × 5.8–7.0 s 全 FS 落平台）**；**long yaw−10° 仍弱**；flightC 按 8 时机敏感（~5.8–7.0 s，早/晚可能掉）；lab ±20°、flightB yaw±10° 不保证。
  - F160 平地（native 档 + 0.60）：W 3 s → dx +1.54 m、dy .02、up_min 1.00；**零杆 3 s → 仍前移 +1.30 m（~0.47 m/s，不会停）**；反向 stick 被钳 0 仍 +0.76 m、晃动 up_min .69 但不倒（**不能倒车**）；wz=0.8 → dyaw −0.7°（**不能转向**）；vy=0.4 → dy .01（**不能横移**）。
  - 停顶/切换：F160→`FACTORY_STAND` 在平台 blend 0/1/3 均稳（up_min≥0.99、tilt≤6.8°）；F160→`2`（v449 零杆）moved 0.07 m；v449(W)→`v` 行走中切换 up_min 1.00。
  - **v449 原始（无任何辅助）**：W=1.2 可上 lab x0=−0.3（xmax 7.61）、wide 9.20、long 3.44、flightB −0.72；**但 lab x0=0.55/−1.0 W=1.2 会摔；verify_v441 原始 lab：0.4 卡 0.76、0.8 到 1.24 z0.59、1.0 摔、1.2 到 10.96**；flightC 起点/速度敏感（probe −10.35 vx1.0 掉；verify_v441 行 0.4–1.2 zmax 0.75–0.78 到顶）。→ 无辅助后 v449 楼梯是起点/速度敏感的；**上楼梯优先用 F160 键控**，v449 用于平地/转向/倒车/摆正。
  - 回归：`test_flip_chain` 17 OK+1 故意 PASSIVE；gamepad/v398 unit 通过；`verify_y22` 30 PASS/0 fail；`verify_v398` 诊断正常；AnyMotion smoke strict 2/2；F160WALK plant 进入/恢复断言 OK；P3 GUI 重启 0 error。
  - **风险**：SIM_ONLY，未上真机/CPRO；`jam_brake` 未实现；速度不跟踪；F160 只前向直行/上楼、不能倒车/转向/横移/零杆停车、非 v449 替代；无自动对正/停顶 → 需用户对准（lab ±10° 可、±20° 掉）并自己掌握按 8 时机（lab 4.3–4.7、wide 8.6–9.2、long 6.0–6.6、flightB 7.0–7.4、flightC 5.8–7.0 s）；long yaw−10° 弱；flightC 24 cm 属 OOD、时机敏感；**只切 model.opt，未改机器人质量/碰撞/摩擦/增益**（26.0 kg vs native 27.512、轮仅 STL vs 圆柱+mesh 等），非 native 全同构。详见 `docs/f160-fsm-gap-analysis-20261221.md`（现行）与 `docs/unified-models-key-switch-20261221.md`（第一阶段）。

### 目录结构
| 路径 | 内容 |
|---|---|
| `as2w_fsm.py`、`run.sh` | **FSM 入口（原本体配置）**：世界地图 + 我们的 Y23 机器人 + 原 FSM 环境/增益；技能（FLATWALK = v449 合一模型、**F160WALK = v453 F160 合一模型（2026-12-21 晚并入，按键 v/R3）**、FACTORY_STAND、GETUP、TRICKS、BACKFLIP、SIDEFLIP、SPIN、STUNT 旧 11 个）、FSM（混合/空翻队列/倾倒保护/输入过滤/**仅按键模型切换，无场景/几何自动逻辑**）、手柄与键盘、运动日志。**不含 AnyMotion** |
| `f160_stair.py` | **v453 F160 合一模型实现**：342 obs（6×57，最新在前，上拍=摆腿限制后动作）/16 act；ONNX（EMA/cap 已烘图）+ 摆腿软限位（轮-世界法向力 <5 N）；腿 `default+0.25a`、轮 `10a`；SHA 校验；被 `as2w_fsm.py` 的 `F160WALK`（键 `v`/R3）使用；只读本体观测（IMU/关节/轮接触/指令/进入瞬间 yaw）；**无场景/世界坐标** |
| `anymotion.py`、`run_anymotion.sh`、`gamepad.py` | **官方 AnyMotion 独立脚本（104 动作；长程）**：官方场景/机器人/环境；`obs_hist[1,10,60]+goal[1,470]→action[1,16]`；**播完不回起点、位置累积**（anchor=当前 root xy；`--start` 为初始锚点）；`--all/--clips/--loop/--cycles/--duration`；窗口（键盘+手柄）与 `--headless`；CSV/官方对照；手柄读取类从原 FSM 提取 |
| `official_mjlab/`、`dist/` | **官方 mjlab 配置/资产包（迁移前冻结基线）**：`README.md`、`official_mjlab.json`、`robot_as2w_official.xml`、`provenance.json`、`SHA256SUMS`；`dist/as2w-official-mjlab-20261216.tar.gz`（42.3 MB / 166 文件，SHA-256 `24dcb052…`）；`python tools/pack_official_mjlab.py` 重建 |
| `flat/` | **唯一世界地图** `as2w_scene.xml`（28×24 m 地面/边界墙 ±13.6/±11.6：实验室楼梯、台阶 B/C、旧石阶+下坡、**2026-12-18 新增宽踏面楼梯（y=-10.2）与长楼梯（y=-5.2）**、碎石路、4 圆锥、沙/泥/水、障碍测试带、7 个相机）；`make_world.py` 可逐字节复现（读 `flat/src/as2w_terrain_lab.xml`）；`flat/meshes/*.STL` 机器人网格（运行必需）；`as2w_scene_any.xml`/`make_any_scene.py` 为双合同历史产物（不再默认）；统一模型 `as2w_scene_official.xml`/`make_official_scene.py` 仅在归档分支 `unify-official-mjlab` |
| `policies/` | ONNX 策略与运行时资产：`v449/v448/v447/v446/v441/v439/v398/v346`、`y22_kd1`、`y21`、`getup16/18`、`backflip`、`sideflip_actor.npz`、`stunt*.onnx`、`flatstep/landing/bipedstand/glide*/stair20/b22v3b2` 等；各版本 `*_MANIFEST.json` / `*_deploy.yaml` / `*_actual_runtime_flags.json` / `*_README.md`；**`p3_stair_u11a_m40/`（P3 楼梯专家主推）、`p3_stair_u10a_m120/`（备选）——2026-12-17 交付包，存档未接入 FSM**（用户 2026-12-18"先不替换"）；**`f160_v453/`**（v453 F160 上楼：`policy.onnx` + `export.json` + `contract.json` + `golden.json` + `README.md`/`SIM2REAL.md` + `PROVENANCE.md`，2026-12-21 接入） |
| `assets/` | 空翻/特技参考资产：`backflip-reference.npz`、`sideflip-reference.npz`、`spin_tapes.npz`、`sideflip/`、`stunt/*.npz`（11 个参考动作）；**`anymotion/`**：官方 104 技能（`policy.onnx`、`reference/*.bin` 104、`scene.xml`、`scene_323.xml`（3.2.3 兼容副本）、`policy_spec.json`、`clips.json`、`golden.json`、`cpu_eval.json`） |
| `tests/` | 回归与诊断：`verify_v441.py`/`verify_v398.py`/`verify_y22.py`、`test_flip_chain.py`、**`test_unified_models.py`**（合一模型按键切换 21 项 + 静态审计：状态机无场景/自动逻辑）、`test_gamepad_unit.py`、`test_v398_unit.py`、`test_anymotion_long.py`（独立 AnyMotion）、**`probe_new_stairs.py`**（新楼梯精确 AABB + P3 专家独立探针，未经 FSM）、`pad_sim.py`；已删除/归档（`_workbench-temp/obsolete-tests-20261221/`）：旧 approach/自动接管测试 `test_stair_assist.py`、`test_stairs_lane.py`、`test_entry_v447/448/449.py`、旧 `test_f160_stair.py`、`probe_f160_*`、`diag_stair*`、`extra449.py`、`replay_log449.py`；旧 in-world AnyMotion 测试随其移除（在 `f38ea78`/归档分支） |
| `tools/` | `anymotion_core.py`（AnyMotion 合同/指标 + 官方机器人玩家，独立脚本与 runner 共用）、`anymotion_run.py`（官方场景批量复验/对照运行器：单条/`--all`/`--compare`）、`pack_official_mjlab.py`、`make448.py`/`make449.py`、视频脚本；**`p3_stair_ref_policy.py`**（P3 楼梯专家交付包黄金参考）、**`p3_stair_policy.py`**（ONNX/obs486/Option A 独立模块，**未接入 FSM**）；`tools/patches/`、`tools/legacy/` 存档 |
| `eval/` | `eval/y23/`、`eval/y22/`、`eval/official/`、`eval/real_course/`、`eval/anymotion/`（官方 104 复现证据）、`eval/stunt_mimic/`（已移除 Stunt42 存档）、`eval/migration_20261216/`（统一迁移证据）、`eval/fsm_anymotion_split_20261216/`、`eval/world_wide_long_stairs_20261218/`、`eval/p3_stair_20261217/`、`eval/f160_stair_20261221/`（**历史**：已删除的自动接管实验）、**`eval/unified_models_20261221/`**（现行：无场景自动逻辑 + 按键切换合一模型证据）；详见 `eval/README.md` |
| `docs/` | 诊断/交付报告：后空翻落地、侧空翻修复/复核、特技失败数据、执行层对拍、`anymotion-inworld-config-20261216.md`、`global-unify-mjlab-plan-20261216.md`、`global-unify-migrate-status-20261216.md`、`fsm-original-anymotion-split-20261216.md`、`world-wide-long-stairs-20261218.md`、`p3-stair-handoff-20261217/`（P3 楼梯专家存档）、**`unified-models-key-switch-20261221.md`**（现行：删场景自动逻辑 + 按键切换 v449/F160 合一模型）、`f160-stair-20261221.md`（**历史**自动接管实验）、`f160-stair-handoff-20261221/`（F160 交付包文档副本） |
| `data/` | 诊断数据：`backflip_diag*.csv`、`sideflip_*` CSV/PNG/npz、`stunt_gui_*`、`stunt_run7_1325/`、`glide*_contract.json` |
| `logs/` | 关键评估日志：`entry447/448/449.log`、`flip_base.log`、`flip_after*.log`、`verify_v398_rerun_20261216.log` |
| `videos/` | 演示视频与截图 |

> 已移出仓库（保留在本地 `_workbench-temp/as2w_fsm_history/`，不随 repo）：运行日志 `motion-*.csv`（约 10.5 GB）、`v9/` 与根 `meshes/` 旧版重复网格、`stunt_scan/` 特技 DR 扫描 rollout、`frozen/`、备份 `as2w_fsm.py.bak-*` / `as2w_fsm_rebuilt.py`、旧场景 `as2w_scene.xml` / `as2w_unified.xml`、`model_14000.pt`、`reexport.onnx`、`flat/as2w_terrain.xml.bak-*` 等。仓库约 190 MB（`policies/` 69 MB、`assets/` 65 MB、`flat/meshes/` 29 MB、`videos/` 20 MB）。

> 说明：`--script` 无窗口模式从出生点 (0,0) 朝 +x 走；0.6 m/s×2 s 后约在 x≈0.9 的空地做空翻；若用 1.0 m/s×2 s 会走到沙板边（x≈1.4），空翻可能被 4 cm 板边/沙面绊倒——这是场地位置问题，不是动作失败（空翻回归见 `tests/test_flip_chain.py`，在 (6,-8) 空地测试）。

### 回归脚本
在**仓库根目录**执行（`tests/` 里的脚本会自行把仓库根加入 `sys.path`；`--model` 等相对路径以根目录为基准）：
```bash
# FSM（原配置）
./run.sh --headless --cmd 0.6,0,0 --script "FACTORY_STAND:0.5,FLATWALK:2,BACKFLIP:3,SIDEFLIP:3,FACTORY_STAND:3"
python tests/test_gamepad_unit.py
python tests/test_v398_unit.py
python tests/verify_v441.py          # 原始 v449（无辅助）平地/停起/楼梯/台阶/碎石/圆锥/石阶：flat 行不变；lab 原始 0.4 卡/0.8 部分/1.0 摔/1.2 上（见限制）
python tests/test_unified_models.py  # 合一模型按键切换 21 项 + 静态审计（无场景/自动逻辑；21 OK/0 FAIL）
python tests/test_flip_chain.py      # 空翻连续动作 18 场景（17 OK + 1 故意 PASSIVE）
python tests/verify_y22.py           # y22/y21 图内模式（非场景状态机）30 PASS/0 fail
# AnyMotion 独立脚本（官方 AnyMotion 场景/机器人/环境；长程）
python tests/test_anymotion_long.py  # 逻辑 + 位置承接 + 单动作漂移 + 104 全量 + 官方对比
./run_anymotion.sh --list
./run_anymotion.sh --all --headless --out /tmp/any.csv --compare eval/anymotion/official_skills.csv
./run_anymotion.sh --all --cycles 10 --headless     # 长程 1040 clip
./run_anymotion.sh --all --loop                     # 窗口：104 全循环（Ctrl+C / 关窗退出）
```
P3 上把 `python` 换成 `/home/robot/venvs/mujoco/bin/python`（`run.sh`/`run_anymotion.sh` 已自动使用 venv）。

### 已知限制（截至 2026-12-16 晚，详见文末各节）
- v446/v447/v448/v449 权重为 `UNEVALUATED`（无 C++/Torch 对拍、无真机）；P3 为 mujoco 3.2.3，而 v441 包内验证环境为 mujoco 4.0.1（官方 120 例绝对值不可直接外推）。
- 空翻在特技/起身等非站立过程中按 L1/R1 会等当前技能结束并停稳后再执行；PASSIVE 下不 arm。
- GETUP 在部分摔倒姿态较慢（实测约 11 s 才起身），不要 7 s 就重置。
- 真机/CPRO 部署与 C++ 对拍不在本仓库范围。
- **Stunt42 已全部移除**（2026-12-16）：只按"末态稳定 / 交付包 functional"筛的 6 个，中间动作（翻转/跟踪）不达标；旧 `j..p` 11 个 STUNT 演示键未动。
- **全局统一迁移已停止/回退（2026-12-16 晚）**：统一官方配置下 v449 楼梯/入口/旧石阶/慢速爬楼与 STUNT 2/4/5/6/8/11 未过门（`test_stair_assist` 7 OK/46 FAIL、`test_entry_v449` 11 FALL 等；诊断：primitive 碰撞机器人 + 训练合同失配，需按新合同重训）。当前 FSM 已恢复原配置（`test_stair_assist` 53 OK/0 FAIL 等全部恢复）；统一模型/迁移证据归档在分支 `unify-official-mjlab`、`docs/global-unify-migrate-status-20261216.md`、`eval/migration_20261216/`。
- **AnyMotion 独立脚本**：在**官方场景**（无限平面，无我们的世界地图/楼梯/障碍）单独跑；不与 FSM 互操作（互不共享实时状态）；长程为**位置累积**（anchor=当前 root xy；`--start`/`R` 才回起点）；104 全序列净位移近似相消（终点可能接近起点，但过程不回起点；单动作循环/中途会累积移动）；Stop 当前动作时机器人留在原地（可能中途姿态），下一个 clip 会在该位置重置到 reference 第 0 帧姿态；未做 self-collision 审计与 GPU strict；`scene.xml` 与官方 MJB 有毫米/小角度级差异（104/104 结论一致）；mujoco 3.2.3 自动用 `scene_323.xml` 兼容副本；`tools/anymotion_run.py` 保留为官方场景批量复验工具（3.11 viewer 退出用 `os._exit(0)` 规避段错误）；手柄 R2 组合键仅在独立脚本里（FSM 的 R2/R3/L3 不使用）。
- **状态机无场景自动逻辑（2026-12-21 晚，用户强制）**：已删除全部 approach 对正/居中、楼梯/地形识别、自动接管、自动停顶、世界坐标门控与相关开关（`--no-stair-assist`/`--no-f160-auto` 等）；`tests/test_unified_models.py::test_static_audit` 静态审计通过。无自动后：楼梯由用户按键切模型+摇杆手动走；需自己对准/对位并掌握按 8 时机（到顶前 1–2 步按；现行 F160 native 档+满 W 0.60：lab 4.3–4.7 s、wide 8.6–9.2、long 6.0–6.6、flightB 7.0–7.4、flightC 5.8–7.0 s；lab ±10° 可、±20° 掉；long yaw−10° 弱；flightC 24 cm OOD 时机敏感）。
- **合一模型 F160（2026-12-21 晚并入，按键 v/R3；SIM_ONLY）**：v453 F160 m160（342 obs/16 act）；只支持**前推直行/上楼**；**满 W→F160 vx=0.60**（评测扫速 0.30–0.65 内、高于训练楼梯 0.30–0.45）；**零杆仍前移 ~0.47 m/s（不会停）**、反向钳 0 仍前移（不能倒车）、不能转向/横移；到顶/要停按 `8` 站定或 `2` 切 v449（零杆停）；`2`=v449、`v`=F160 直接切换（行走中不瞬移腿）；`--no-f160` 关模型；`--no-f160-heading-hold` 关航向保持；**F160WALK 默认 native 物理档（5 ms implicitfast/elliptic/impratio10，离开恢复 FSM 1.25 ms），`--f160-plant fsm` 对照**；**2026-12-21 晚修复 `_wheel_loads` 漏静态楼梯体 bug** 后：可上 lab/wide/long/flightB/flightC（lab 0/±10°、wide 0/+10°、long 0/+10°、flightC 4 起点×5.8–7.0 s 全 FS 落平台）；**long yaw−10° 弱、flightC 时机敏感**；`jam_brake` 未实现；速度不跟踪；未上真机；非 v449 替代；只切 model.opt 未改机器人质量/碰撞/摩擦/增益。详见 `docs/f160-fsm-gap-analysis-20261221.md`。
- **v449 原始（无任何辅助）楼梯**：起点/速度敏感：lab x0=−0.3 W1.2 可上，但 x0=0.55/−1.0 W1.2 会摔；verify_v441 lab 原始 0.4 卡 0.76 / 0.8 到 1.24 z0.59 / 1.0 摔 / 1.2 到 10.96；wide/long/flightB W1.2 可上；flightC 起点/速度敏感。上楼梯优先 F160 键控；v449 用于平地/转向/倒车/对位。
- **新增楼梯（2026-12-18）**：宽踏面楼梯（y=-10.2，宽 2.0 m，5 级×0.16 m，踏面 0.70 m，x 2.5..9.8）与长楼梯（y=-5.2，宽 1.6 m，9 级×0.15 m，踏面 0.30 m，x -4.2..3.3）已加入世界地图；只作手动/按键模型测试场景（无自动辅助）。宽踏面到翻转空地 (6,-8) 净距 1.0 m（已从 y=-9.3 南移）；长楼梯 x0=-5.2（第一级前 1.0 m）会让 P3 专家探针横向漂出 1.6 m 梯段。
- **P3 楼梯专家（U11a m40 / U10a m120）已存档、未接入 FSM**（用户 2026-12-18"先不替换"）：`policies/p3_stair_*`、`docs/p3-stair-handoff-20261217/`、`tools/p3_stair_ref_policy.py`、`tools/p3_stair_policy.py`、`tests/probe_new_stairs.py`。此前 2026-12-17 的 FSM 集成实验（台阶 B/C 自动由 P3 爬、实验室 1.2 m 仍 v449）已回退；`as2w_fsm.py` 当前无 P3 集成。**能力边界**：上行楼梯专家（0.30–0.38 m/s 直行、yaw_ref 航向保持）；向下/长距离直行/停启/转向未成；训练包络 riser 0.10–0.20 m、tread 0.30–0.90 m、宽 1.6–4.0 m、n 2–9（实验室 1.2 m、旧石阶 30 cm 在包络外）；交付包未过全部验收门（空抬/早抬 43/48%、clean 22% 等）；真机/ARM64 未做（SIM_ONLY）。

---

## 历史记录（2026-12-08 起，按时间追加）

> 说明：以下为按时间追加的交付/调试记录，文件名、目录与 P3 路径按**当时**布局书写（例如旧根目录的 `verify_*.py` 现位于 `tests/`，`y23_eval/` 现位于 `eval/y23/`，`stunt/`、`sideflip/`、`*reference.npz`、`spin_tapes.npz` 现位于 `assets/`）。当前布局见本页顶部。

## 启动

```bash
ssh robot@<P3-USB-IP>        # 密码见现场交接（已脱敏）
cd /home/robot/as2w_fsm
./run.sh                        # 图形界面；自动 DISPLAY=:1 + 关息屏
```

按键在**终端**里输入（不用回车）；viewer 窗口自带键位会抢 WASD。

| 键 | 功能 |
|---|---|
| `8` | 官方站姿（kp200/kd4）|
| `1` | 起身 → 自动回站姿 |
| `2` | 进入平地模式（直接进策略，无中间态）；按 W/A/S/D/Q/E 才动 |
| `3` | 小动作·坐 sit |
| `4` | 小动作·摇爪 shake |
| `5` | 小动作·扭腰 twist |
| `9` | 小动作·跳 jump |
| `7` | 小动作循环切换（备用快捷键，7 依次 sit→shake→twist→jump）|
| `6` | 后空翻（演示：翻完自动复位到官方站姿）|
| `0` | 被动 |
| `W/S` | 前进 +0.3 / 后退 −0.3 m/s |
| `A/D` | 左移 / 右移 ±0.2 m/s |
| `Q/E` | 左转 / 右转 ±0.3 rad/s |
| `空格` | 停车（行走中 0.1 s 后自动回官方站姿）|
| `R` | 重置仿真 |

无界面脚本：

```bash
./run.sh --headless --script "FACTORY_STAND:2,FLATWALK:6,GETUP:6"
```

## 模型与控制链（关键）

模型：`flat/as2w_flat.xml`（26 kg，力矩 motor，dt 0.00125）
**必须**做官方 `AS2WSim` 的两处修改，否则横移/转向必摔：

1. 轮关节 `dof_damping = 0`
2. 关闭机器人自碰撞（ground contype/affinity=1，其余 contype=2/affinity=1）

观测 57 维：`gyro(qvel[3:6])*0.25 + gravity + cmd(vx,vy,wz) + q_rel(16,轮置0) + dq*0.05 + last_action`
**角速度必须用自由关节 `qvel[3:6]`，不能用 `mj_objectVelocity(local)`** —— 这是之前横移/转向失败的根本原因（两者差一个姿态旋转）。

动作：`leg target = DEFAULT + raw*scale(hip .125 / thigh,calf .25)`；`wheel = raw*5`
PD：腿 kp55/kd2，轮 kp0/kd1（力矩在 Python 按 0.02 s 内的 16 个物理子步逐拍计算）

## 验收证据（服务器实测）

官方 harness（`official/flat_sim.py` + `s2s_common.py`）单独跑 policy：

```
zero hold  up_min=1.000
vx +0.3    up_min=1.000  dx=+2.10
vy ±0.3    up_min=1.000  dy=+1.79 / -1.66
wz ±0.3    up_min=1.000
vx +0.8    up_min=1.000  dx=+5.94
```

FSM 长程回归（`flat/as2w_flat.xml`）：

```
站姿 1.000 → 小动作 0.815 → 行走 0.999(2.39m) → 零速回站 1.000
→ 起身 1.000 → 横移 1.000 → 转向 0.999 → 零速回站 0.997
→ 后空翻(翻到倒立) → 演示复位 → 最终 FACTORY_STAND up=1.000
```

## 文件

```
as2w_fsm.py            主程序（可读源码，运行版）
official/              官方 harness（flat_sim.py / s2s_common.py / run_flat.py）
flat/as2w_flat.xml     官方平地模型 + meshes/
as2w_scene.xml         v41 模型（备用）
as2w_fsm_good.pyc      恢复用的历史 pyc（备用）
run.sh                 启动脚本
```

## 状态机约定（2026-12-08 修订）

- 按 `2` 直接进入 FLATWALK，**不再经过 FIXED_STAND**（该状态已从程序中移除）。
- 小动作播完 → 自动回官方站姿（kp200/kd4）。
- 平地模式中零速输入 → 自动切官方站姿 kp200/kd4（这是需求要求的行为）。
- 只有按数字键（1/2/3/4/5/6/9/8/0）才会切换策略/动作。


## 场景与可视化（2026-12-08 新增）

模型：`flat/as2w_terrain.xml`（由官方 `as2w_flat.xml` 扩展，动力学参数不变）

- **深色镜面格子地面**（checker 纹理 + reflectance 0.65 + specular，可看到机器人倒影），
  压暗的环境光/定向光，天空渐变背景，两盏光源，4096 阴影
- **第三人称跟随相机**：每帧把相机 lookat 对准机器人（距离 2.6 / 俯角 −18°）
- **地形分区**：
  - 沙地（黄色，摩擦 1.1，x=+2.6）
  - 泥地（深褐，摩擦 0.42，x=-2.6）
  - 水池（蓝色半透明，软滑摩擦 0.12，y=+4.4）
  - 障碍走廊（红箱 + 立柱）
  - 斜坡（x=+4.2，12°）
  - 台阶三级（x=-4.2）
  - 四周矮墙
- **关节受力着色**：每帧按 |PD 力矩| / 额定力矩 给连杆上色
  （蓝=空载 → 红=接近饱和；用平方根映射放大低负载区间）
  按 **`c`** 键开关着色

默认模型就是 `flat/as2w_terrain.xml`，可用 `--model` 切回 `flat/as2w_flat.xml`（纯平地）
或 `as2w_scene.xml`（v41）。


## 运动能力（2026-12-08 恢复官方能力）

之前为了求稳把速度/加速度砍得太狠（vx ±0.3、accel 0.4 m/s²），实测跟踪很差。
现在恢复 flatstep 合同参数：**accel [4,3,6] / decel [5,3,6]**，
包线 **vx −0.8~+1.2 / vy ±0.6 / wz ±1.2**。

实测跟踪（每组独立起跑，10 s，取最后 3 s 均值）：

```
cmd vx 0.4 -> vx 0.42   dx 3.89 m
cmd vx 0.8 -> vx 0.87   dx 8.09 m
cmd vx 1.2 -> vx 1.30   dx 12.06 m
cmd vy 0.6 -> vy 0.63   dy 5.75 m
```
全程 `up_min = 1.000`。

按键速度：`W=0.8  S=−0.6  A/D=±0.4  Q/E=±0.8`；按键保持判定 0.6 s；
按 `2` 后只等 0.6 s 就能接收指令（原来 1.8 s）。


## 控制方式（2026-12-08 修正）

- **方向键可以直接进入行走**：站着时按 `W/A/S/D/Q/E` 会立刻切到 FLATWALK 并开始动，
  不需要先按 `2`。（之前要按 2 且 0.6 s 内给指令，否则自动回站姿，表现为"按了没反应"）
- 按键保持判定 1.0 s：终端按住键会重复发送，松手 1 s 后自动归零停车。
- `空格` 立即停车 → 自动回官方站姿。
- `2` 仍然保留为"进入平地模式"的显式入口。


### 2026-12-08 控制手感修正

- **去掉"按 2 后 0.6 s 没方向就回站姿"**：现在按 2 会一直停在平地模式等你给方向。
- **只在真正走过之后**，零速 0.3 s 才自动回官方站姿（按空格同理）。
- **修复一顿一顿**：原来每次按 W 都会重新请求进入 FLATWALK，导致状态被重入
  （指令清零再爬升）。现在"已在目标状态直接返回"，按住键期间速度突变次数 = 0。
- 按键保持判定放宽到 1.5 s。


### 按键扫描（2026-12-08）

- 终端按键：`select` 每 **0.1 s** 扫描一次；按住键期间只要 0.1 s 内有新按键就保持，
  释放后 **0.1 s 内**指令归零（松键即停）。
- `run.sh` 启动时执行 `xset r rate 200 30`（重复延迟 200 ms、30 次/秒），
  让"按住 = 连续指令"稳定工作。


- `R` 现在是**完整重置**：仿真状态复位 + 强制回到官方站姿。


### 2026-12-08 小动作/后空翻被打断的修复

原因：方向键在 GUI 层**无条件**请求切到 FLATWALK。按住方向键时按键重复每 30 ms
发一次，因此刚按小动作（3/4/5/9）或后空翻就会被方向键请求立刻切回行走，
表现出来就是"一按就摔"。

修法：**只有处于 FACTORY_STAND（空闲站姿）时，方向键才自动进入行走**；
在 TRICKS / BACKFLIP / GETUP / PASSIVE 等状态下方向键只改速度指令、不切状态。


### 2026-12-09 加入脚本 SPIN（AS2W_SPIN_SCRIPTED_v0_DEPLOY_20261209）

无 ONNX、纯反馈的脚本控制器，热键 **`T`**，按住 `Q/E` 给偏航指令（松开 0.5 s 后自动回站姿）。

实现要点（`docs/scripted_contract.md`）：

- 姿态：官方 `20261203-192214` 在 502.5 s 的 lowstate（前腿伸展、后腿收拢）
  `pose = [0.338,1.067,-1.115, -0.422,0.925,-1.040, -0.420,-0.175,-1.487, 0.224,-0.071,-1.502]`
- 现场修复：`rear_thigh_offset = -0.10`、`rear_calf_offset = -0.40`（后膝离地）
- 前 calf 俯仰 PD：`kp_pitch 0.6 / kd_pitch 0.08`，`pitch_target 2°`，限幅 ±0.45
- 轮差速：`d_half = ff_yaw(5.5) * wz_cmd`，`FL=RL=-d_half`、`FR=RR=+d_half`，限幅 ±90
- `wz_cmd` 20 rad/s² slew、限幅 ±14；腿 kp200/kd4、轮 kp0/kd1

实测（terrain 场景）：

```
SPIN 10 s : 20.5 圈（≈12.9 rad/s），up_min 0.68，z 稳定 0.21~0.43
松开指令 → 0.5 s 后自动回 FACTORY_STAND
```


### 2026-12-09 SPIN 升级到 v0.1（含站立→spin 过渡段）

按 `AS2W_SPIN_SCRIPTED_v0.1_DEPLOY_20261209/reference/t15_stand_spin_stand.py` 加入三段入口：

| 段 | 时长 | 内容 |
|---|---|---|
| A | 0.5 s | 保持官方站姿 |
| B | 1.2 s | 站姿 → spin 姿态 smoothstep 混合 |
| C0 | 0.4 s | 前 calf 额外抬升 `+0.05·s + 0.04·tail`（v0.1 原值 0.14/0.12 在本 MJCF 会把机身顶翻，已按实测调小）|

（v0.1 的 B 段原本是官方 500.0→501.6 s 回放，我们没有官方 joint 轨迹数据，用 smoothstep 近似。）

实测（terrain）：

```
入口 0~1.8 s : up 0.99 → 0.97 → 0.82（无磕碰）
稳态 spin    : 21.8 圈 / 12 s（≈1.8 圈/s），up_min 0.72，z≈0.25
松开按键     : 轮速降 0 + spin 姿态 1.6 s 混合回站姿；若仍倾倒由跌倒保护 → GETUP 起身
```

已知限制：**spin→stand 退出段**仍会倾倒，需要 v0.1 里 E0/E 段的官方 504.8→506.5 s 回放数据才能优雅回站；
目前靠 GETUP 兜底（能站起来）。


### 2026-12-09 加入侧空翻 SIDEFLIP（AS2W-SF500-warmdr-20261209_DEV_ONLY）

热键 **`F`**。用包内 `runtime/actor_numpy.py` 的 numpy ELU MLP（57→512→256→128→16），
不走 onnxruntime：

- obs57：`ang_vel*0.25 | gravity | 相位三元组(frame/119, sin, cos) | 12腿-default+4零 | dq*0.05 | last_action`
- 动作：`target = ref[frame] + clamp(a*scale, ±0.15 腿/±4.5 轮)`，scale hip .125 / thigh,calf .25 / wheel 5，
  腿贴限位 −0.008、轮 ±65；增益腿 55/2、轮 0/2
- **参考带 npz 实际是"每腿 4 值交错"**（yaml 写的是动作顺序），必须 `perleg_to_canon` 转换——与后空翻同一个坑
- 120 帧 @50 Hz（2.4 s），末尾保持 0.6 s 再交 FACTORY_STAND

实测（terrain）：

```
f 0   up=+1.00  起始
f25   up=+0.99
f50   up=-0.76  空中翻转（侧翻）
f75   up=+0.96  落回
f100  up=+0.89
之后  → 落地后姿态不稳（up 0.6 左右），交站姿时倾倒 → 跌倒保护 → GETUP 起身
```

**结论**：翻转动作本身成功，但**落地稳定性在本 MJCF 里没复现 Isaac 的 clean 24/24**；
这与包自身状态一致（`DEV_ONLY`、strict 0/24，未过 joint-limit/峰值速度门）。


### 2026-12-10 侧空翻换成 hold70 版（已能落地站稳）

按 `AS2W-SF500-hold70-20261210_DEV_ONLY/runtime/sideflip_skill.py` +
`runtime/landing_hold.py` 原样移植：策略 0~69 帧 55/2 → **frame 70 起软着陆保持**：

| 段 | 时长 | 目标 / 增益 |
|---|---|---|
| POLICY | 0~69 帧 | `ref + clamp(actor*scale)`，55/2 |
| WAIT | — | 等触地：`frame≥70 && up≥0.90 && z≤0.50` |
| CATCH | 0.20 s | 保持触地实测姿态，55/2 |
| RISE | 0.60 s | 触地姿态 → 官方站姿，55/2 → 120/6 → 200/4 |
| HOLD | 1.00 s | 官方站姿，200/6 |
| DONE | 门控 | `up>0.93 && z>0.30 && |ω|<1.0` 才交 FACTORY_STAND，6 s 超时转 FAULT（零阻尼）|

实测（terrain 场景，400 拍）：

```
无抖动          : 10/10 PASS（end_up=1.00, FACTORY_STAND, 交接 t=3.18 s）
jitter 0.008    :  9/10 PASS（1 例翻后倒地由 GETUP 救回）
```

对比旧版：**0/10 → 10/10**。`q_limit_excess` 仍为 0.046~0.049（strict 门未过，与包状态一致）。


### 2026-12-10 空翻落地恢复时间压缩

原实现落地后保持过久，已压缩（通过率不变）：

| 动作 | 参数 | 交接时间 | 通过率 |
|---|---|---|---|
| 后空翻 | 保持 `HOLD_S 1.2 → 0.35 s` | **1.54 s**（原 2.38 s）| 10/10（jitter 0 / 0.008）|
| 侧空翻 | `CATCH 0.20→0.15 / RISE 0.60→0.35 / HOLD 1.00→0.30` | **2.18 s**（原 3.18 s）| 10/10（jitter 0 / 0.008）|

GUI 自动日志实测状态切换：

```
FACTORY_STAND 0.02 → BACKFLIP 1.30 → FACTORY_STAND 2.84   （1.54 s）
→ SIDEFLIP 4.28 → FACTORY_STAND 6.46                       （2.18 s）
```


### 2026-12-10 修复"第二次侧空翻必失败"

**现象**：第一次侧空翻成功，第二次必失败（卡在 WAIT 等触地 → 摔倒）。

**根因**：`FSM._blend()` 在 `blend_s == 0` 时直接 `return out`，**没有把技能当前的
kp/kd 写入仿真**。侧空翻各段增益（55/2 → 120/6 → 200/4）因此全部没生效，
仿真一直沿用上一状态（FACTORY_STAND）的 200/4，导致每次翻转的动力学随上一次的状态漂移。

**修复**：`_blend()` 在 blend 结束/为 0 时也执行 `set_gains(sk.kp, sk.kd)`。

**验证**：

```
连续 5 次侧空翻：5/5 PASS（handoff 均 2.18 s）
全技能链：FLATWALK 1.00 → TRICKS 0.82 → BACKFLIP(-1.00→1.00, 1.54 s)
         → SIDEFLIP(-0.93→1.00, 2.18 s) → BACKFLIP → SIDEFLIP → GETUP 全部正常
```


### 2026-12-10 SPIN 按 v0.1 完整时序重做

按 `AS2W_SPIN_SCRIPTED_v0.1_DEPLOY_20261209/reference/t15_stand_spin_stand.py`：

| 段 | 时长 | 内容 |
|---|---|---|
| A | 0.5 s | 官方站姿保持 |
| B | 1.0 s | 入口混合（原版为官方 500.0→501.6 s 回放；我们没有该段数据，用 smoothstep 近似）|
| C0 | 0.3 s | 前 calf 抬升 `+0.14·s + 0.12·tail`（原值在我们 MJCF 会把机身顶翻，取 0.05/0.04）|
| C | 持续 | spin：前 calf 俯仰 PD + 5.5×wz 轮差速 |
| D | 0.4 s | 降速保持 spin 姿态 |
| E0 | 0.5 s | 抓住实测姿态（catch）|
| E | 1.0 s | 抓取姿态 → 官方站姿 |

退出段用上了从 `03-仿真sim2sim/仿真证据/official-turn-replay-20261206/official_mimic_spin_reference.csv`
提取的**官方 504.8 s 姿态**（原版 E0 需要）。

实测（terrain）：

```
spin 4 s : up_min 0.71, 4.0 圈
spin 6 s : up_min 0.71, 8.6 圈
spin 8 s : up_min 0.71, 13.2 圈
```

**已知问题**：停转（松开 Q/E）后机器人仍会前倾倒地，由跌倒保护 → GETUP 起身兜底。
原因：spin 时是 45° 前轴支撑姿态，轮子一停就失去支撑；原版 t15 的 E 段需要
官方 504.8→506.5 s 的**逐帧回放**，我们只有 504.8 单点姿态。


### 2026-12-10 SPIN 改为按 T 自动"站立→转一圈→回站"

不再需要按住 Q/E。流程：

1. A 0.5 s 站姿保持 → B 1.0 s 入口 → C0 0.3 s 前 calf 抬升
2. C 段用偏航目标控制器 `wz = clip(k_yaw*(2π − yaw), 0, wz_max)`（k_yaw 6.0 / wz_max 11）
3. 累计偏航到 **360°** 后进入 D（0.4 s）→ E0（0.5 s catch）→ E（1.0 s 回站姿）
4. 结束自动回 FACTORY_STAND

实测：**能转满约 346°~357°**（一次 T），但**退出段（E）仍会前倾倒地**，
由跌倒保护 → GETUP 起身，最终站好（全程约 8.3 s）。

原因：spin 结束瞬间机器人是 45° 前轴姿态，官方 t15 的 E 段需要
官方 504.8→506.5 s 的逐帧回放才能把身体"抬"回四轮站姿，我们只有 504.8 单点姿态。


### 2026-12-10 SPIN 按 t15 精确复刻后的现状

从 t15 源码里找到三处之前漏掉的细节，已全部照做：

1. 轮子 kd = **4**（t15 调用 `sim.step(kp=200, kd=4)`，所有关节同增益）
2. C/D 段轮目标带 **+3.0 rad/s 共模偏置**（`c_eff = common`）
3. 退出段：**D(0.4s) → E0(0.3s 平滑到官方 504.8 姿态) → E(1.7s 到站姿)**

结果大幅改善（此前 C 段就倒）：

```
t=2.00 up=+1.00 yaw= 25°  C
t=2.40 up=+0.87 yaw=280°  C
t=2.80 up=+0.99 yaw=342°  D
t=3.20 up=+1.00 yaw=347°  E0
t=3.60 up=+1.00 yaw=346°  E
t=4.00 up=+0.87 yaw=351°  E   ← 开始掉
t=4.80 up=+0.33 yaw=344°  E   ← 倒地，GETUP 救回
```

**仍差最后一步**：E 段（504.8→506.5 s）在 t15 里是**官方逐帧回放**，
我们只能线性插值到站姿，最后 1 s 会前倾。

官方回放数据（`lowstate.npz`，500–506.5 s）原先在
`_workbench-temp/bank-hs-20261129/official_vy/out/`，该目录已被清理，
`X:\Items\as2w` 备份里也没有；本地只有 501.23–505.42 s 的 CSV（够 E0，不够 E）。
拿到这份官方采集（`20261203-192214`）后接上即可完全复现视频效果。

## 运动日志（debug 用）

```bash
# 无界面录制
./run.sh --headless --cmd 0.8,0,0 --log /tmp/motion.csv --script "FACTORY_STAND:1,FLATWALK:4"

# 图形界面：按 L 开始/暂停录制，文件自动命名 motion-YYYYmmdd-HHMMSS.csv
```

每 20 ms 一拍，列包括：
`t, state, cmd_vx, cmd_vy, cmd_wz, x, y, z, upright, gx, gy, gz,
 q0..q15, dq0..dq15, tau0..tau15`


### 2026-12-08 后空翻按 dr199 合同实现（已能落地）

之前的错误做法：只播参考带、没有任何策略/相位/落地保持，所以必然翻倒。
按 `deploy_dr199_landing_20261208_DEV_ONLY/tree/models/dr199/deploy.yaml` 重写：

- obs57：`ang_vel*0.25 | gravity | phase_triple(x=frame/119, sin, cos) | 12腿-default + 4零 | dq*0.05 | last_action`
- 动作：`target = ref_tape[frame] + clip(policy(obs) * scale)`，hip 0.125 / leg 0.25 / wheel 5.0，
  残差限幅 leg ±0.19 rad、wheel ±6 rad/s，轮目标 ±65，腿目标贴关节限位 −0.008
- **参考带行布局是"每腿 4 值（hip,thigh,calf,foot）"**，不是 yaml 里写的"12腿+4轮"；
  必须用 `perleg_to_canon` 转换一次（这就是之前翻车的根因）
- **第 60 帧（1.2 s）停带**，用 `200/4` 把目标混合到官方站姿并保持（包内 evidence 验证到 +6 kg）

实测（terrain 场景）：

```
t=0.0s up=+1.00 起始
t=0.8s up=+0.49 翻转中（倒立属正常）
t=1.6s up=+1.00 落地成功
t=2.4s up=+1.00 FACTORY_STAND
```


### 2026-12-08 后空翻真正跑通的最后一处

参考带本身在 55/2 下**能完整翻转**（开环实测 up_min −0.99、z_max 0.76）。
之前翻不起来的原因是**进态做了 0.8 s 增益混合**（200/4 → 55/2），正好盖住起跳阶段，
腿太软跳不起来。后空翻改为 **blend = 0（立即 55/2）**。

实测（terrain）：

```
f  0 up=+1.00 z=0.43  起始
f 10 up=+0.99 z=0.32  下蹲
f 20 up=+0.74 z=0.45  起跳
f 30 up=-0.56 z=0.71  空中翻转
f 40 up=-0.51 z=0.73  继续翻转
f 50 up=+1.00 z=0.52  落回
f 60 up=+1.00 z=0.41  站稳
→ up_min=-1.00, z_max=0.74, 结束 FACTORY_STAND up=1.00
```


### 2026-12-08 摔倒→起身（GETUP）实测与结论

链路已经接上：跌倒保护 → PASSIVE → GETUP → FACTORY_STAND。实测三种倒地姿态：

| 起始姿态 | 起身策略 | 当前处理 |
|---|---|---|
| 趴着（prone）| 能部分恢复（靠 righting 推起）| 正常 |
| 仰面（supine，后空翻落背）| **起不来**（upright 始终 −1.0）| 6 s 后自动摆回官方站姿 |
| 侧躺（roll 90°）| **起不来** | 6 s 后自动摆回官方站姿 |

根因：GETUP v1.6 合同要求
`default = [0,0,0,0, 0.8×4, -1.6×4]`（by-type）、`q_cmd = default + 0.35*output`，
并且是 **staged → righting → exit blend 三段式**；我目前只实现了简化的 righting 单段，
仰面/侧躺需要 staged 阶段（先做翻滚再起）才有效。

保险：若 6 s 内没起来，自动 `teleport(STAND)` 回官方站姿并打印
`[getup] righting failed -> reset to official stand`，保证流程不卡死。


### 2026-12-08 起身控制器按 v1.6 runtime 完整移植（已全部通过）

按 `AS2W_GETUP_HYBRID_v1.6_DEPLOY_20261203/runtime/action.py` 原样移植：
`righting（策略残差）→ rescue kick（最多 4 次，左右交替）→ tidy（收拢腿，hip 保持）
→ rise（官方 PD 起身）→ hold`，增益全阶段腿 200/4、轮 0/2，目标 clip (lo+0.06, hi−0.06)。

关键缺失是 **rescue kick 阶段**：仰面/侧躺时策略推不动，必须靠单侧蹬地把身体翻过来。

实测（三种起始倒地姿态，16 s）：

| 起始 | 轨迹（upright） | 结果 |
|---|---|---|
| 仰面（后空翻落背）| −1.0 → −0.91 → **0.98** → 1.0 | ✅ 站起来 |
| 趴着 | 0.0 → −0.84 → **0.76** → 1.0 | ✅ 站起来 |
| 侧躺 | 0.02 → −0.97 → −0.91 → **0.99** → 1.0 | ✅ 站起来 |

三者最终都进入 FACTORY_STAND（up=1.00）。

## 已知限制

- 后空翻：能完整翻转，但本模型无法落正，结束后自动复位到官方站姿（演示用）
- 速度安全域：vx −0.3~+0.35、vy ±0.3、wz ±0.6；方向反转必须先经过零点
- 小动作 shake 在 v41 模型上会摔（flat 模型正常）

### 2026-12-10 接入倒立族（Q2H/H2Q/H2H）+ 左360 DR 版

参考来自 `data/train_refs/*.npz`（只含 samples，无 init_qpos）：已按
`samples[0]` 反推 `init_qpos/init_qvel`（quat wxyz、角速度 world→body、base xy 归零）。

| 键 | 技能 | 参考 / 策略 | 我方实测（官方 winding 口径）|
|---|---|---|---|
| `g` | 站→倒立 | Q2H / Q2H_s0 | winding +6.5°、z_max 0.360 —— **没做起倒立**（包内 Q2H_s0 也只有 −0.16 rad，同样没做成）|
| `h` | 倒立→站 | H2Q / H2Q_s0 | −162.5°、tail_up +0.312 —— 翻了但站不稳（包内 endup 0.26）|
| `o` | 倒立跳→站 | H2Q_jump / H2Q_jump_s0 | −100.5°、tail_up **+0.982** ✅（包内 functional true）|
| `u` | 倒立跳 | H2H_jump / H2H_jump_s0 | −73.9°、tail_up +0.953 ✅ 落地站住 |
| `p` | 左360（DR 版）| Q2Q_left360_hold128 / Q2Q_left360_s450_dr | **+363.7°**、tail_up **+0.994** ✅ 整圈侧滚 + 站稳（比原 `l` 的 358.7° 更好）|

结论：倒立族里**只有 jump 变体能落地站住**（与包内 functional 一致）；
`Q2H`（站→倒立）包内本身也没做成，属策略能力限制。

### 2026-12-11 起身切换到 v1.8（AS2W_GETUP_HYBRID_v1.8_DEPLOY_20261210）

**已采用 v1.8 的运行时合同参数**（`runtime/contract.py`）：

| 参数 | v1.6 | v1.8 |
|---|---|---|
| ADAPT_UP | 0.85 | **0.75** |
| ADAPT_SWITCH_H | 0.35 | **0.40** |
| ADAPT_HOLD | 0.20 s | **0.05 s** |
| ADAPT_TIMEOUT | — | **12.0 s**（righting 超时且 up≥0.5 强制切 tidy）|

**策略权重**：v1.8 的新权重 `model_299`（sha 11f8d4b4…）在**我们的 MuJoCo 场景里无法翻正**
（3 种倒地姿态全部失败）。已排除：
- 不是 kp/kd（试过 200/4、85/4、85/2）
- 不是 obs/动作管线（同一套代码下 v1.6 权重 3/3 成功）
- 不是简单超时（跑 30 s、4 次 kick 仍倒立）
- 按 v1.8 自带 eval harness 的 **staged 参考链**（crouch→extend + 残差）实现后仍失败

→ 当前采用 **v1.6 权重（sha d9c3479f…）+ v1.8 参数**，实测：

```
仰面  end_up 1.00  ✅
趴着  end_up 1.00  ✅
侧躺  end_up 1.00  ✅
```

v1.8 权重保留为 `policies/getup18.onnx` 备查。若要启用它，需要把 v1.8 训练配方里的
`staged-rise / support-handoff / roll_brace / predictive-guard` 完整移植（属于较大改动）。

### 2026-12-11 v1.8 运行时移植尝试（staged-rise / roll_brace / action-chain obs）

按包内 `source/as2w_recovery_control.py` + `source/eval_free_pose.py` 移植了 v1.8 真实运行时：

| 组件 | 内容 | 状态 |
|---|---|---|
| `staged_target`（legacy 序）| `prior = initial.lerp(crouch, plant)*(1-extend)`；`target = prior + 0.42*entry*action`；crouch=`[0,0,0,0,0.46x4,-0.72x4]` | ✅ 已实现（`GetUp.STAGED`）|
| **action-chain prev_output** | obs 30:42 用**动作链输出**（归一化命令），不是策略原始输出 | ✅ 已修正 |
| `recovery_roll_brace` | 早期侧向恢复时伸低侧腿（calf +0.38·low_side·ramp）| ✅ 已实现 |
| `latch_handoff` / `stand_integral` | 站立交接与积分偏置 | ❌ 未移植（依赖 harness 的 500 Hz 循环）|

**结果（v1.8 权重 + 完整 staged 链 + roll_brace）**：

```
仰面  up -1.00 → -0.78（卡住）❌
趴着  up  0.00 → -0.78（卡住）❌
侧躺  up  0.02 → -0.78（卡住）❌
```

三种姿态都收敛到 up≈−0.78 后卡住，说明策略只完成了部分翻正；对比 v1.6 权重（同一套 staged 代码）也没有改善。

**为什么无法在包内完成完整移植**：`eval_free_pose.py` 依赖训练侧模块（`train_stair_low_speed_course.OmniEnvironment`、`as2w_knee_envelope`、`as2w_predictive_joint_guard`、`selfright_controller`、`as2w_policy_provenance`）均**不在交付 zip 内**；且其力矩整形 `speed_limited_torque`（0.55×effort 上限 + 关节限位刹车）构成了策略训练时的动力学，我们的 PD 无法等价复现。

**当前决定**：默认回到 **v1.6 权重 + v1.8 合同参数**（3/3 通过），v1.8 权重保留 `policies/getup18.onnx`，staged 代码保留在 `GetUp.STAGED`（默认 False）。

**要真正启用 v1.8 权重，需要交付以下之一**：
1. 训练侧 `OmniEnvironment` + 相关模块（可复现其力矩整形与环境参数）
2. 或由交付方提供打包好的 MuJoCo 回放脚本（含 env 依赖），而不是只有 `eval_free_pose.py` 源码

### 2026-12-11（续）在 P3 上跑通 **v1.8 官方 eval harness** —— 结论：权重本身 pose 敏感

**关键发现**：v1.8 验证用的是 `AS2W_CHAIN_ORDER=officialpd` 链（收拢腿→官方 PD 起身），
且运行时是「**up<0.82 时用策略残差翻正（scale 0.22），接近竖直后切 officialpd 链**」的混合结构
（见 `source/eval_free_pose.py` 主循环 line 560-615）。之前按 legacy staged 移植方向就是错的。

**已在 P3 搭好可运行 harness** `/home/robot/getup_eval`（本地仓库里有全部依赖：
DUAL_DEPLOY harness lib、训练源码快照 code/、官方 URDF+meshes、v1.8 权重）。
运行命令：

```bash
cd /home/robot/getup_eval
PYTHONPATH=/home/robot/getup_eval/code:/home/robot/getup_eval/lib:/home/robot/getup_eval \
AS2W_CHAIN_ORDER=officialpd AS2W_LEG_KP=200 AS2W_LEG_KD=4 AS2W_WHEEL_KP=0 AS2W_WHEEL_KD=2 TS_KICK_UP=-99 \
DISPLAY= /home/robot/venvs/mujoco/bin/python eval_free_pose.py assets model_299.pt pose_bank.json out \
  --seed 7297 --low-support-handoff --predictive-guard --packet-loss 0.02 --roll-brace --family free --free-poses 20
```

（需 `pip install gymnasium stable-baselines3 pyyaml`；P3 已装。另打了 3 处兼容补丁：
`load_flat_model` 去掉 `stair_rise`、`lerp` 前转 float32、补 `as2w_recovery.py`/`selfright_controller.py`。）

**结果（v1.8 权重 model_299，官方 harness，seed 7297）**：

| 姿态集 | 通过 |
|---|---|
| 3 个标准姿态（仰面/趴着/侧躺）| **0/3** ❌ |
| 20 个均匀 SO(3) 自由姿态 | **5/20 = 25%** |

→ 与我们在 MuJoCo 里 3/3 全失败一致：**不是移植方向的问题，是 v1.8 权重对姿态敏感**。
交付包里宣称的 40/50 用的是另一套 pose bank/seed。

**当前配置**：`policies/getup.onnx` = **v1.6 权重**（d9c3479f…，3/3 通过）；
`getup18.onnx` 备查；`GetUp.STAGED` 保留 v1.8 混合运行时实现（默认 False）。

### 2026-12-15 平地模型切换到 y21（deploy_y21_kd1_20261215_DRY_RUN_ONLY）

**模型**：`04-部署\as2w-y21-20261215\deploy-draft\deploy_y21_kd1_20261215_DRY_RUN_ONLY.tar.gz`
→ `models/y21/policy.onnx`（sha256 `558c85b6f447…`，`as2w-y21-kd1`，kd1 memory 家族）。

**合同**（来自 `models/y21/deploy.yaml` + `deploy/robots/as2w/y21/y21_controller.cpp`）：

| 项 | 值 |
|---|---|
| 观测 | **342 = 6 × 57** 历史帧，最新帧在前；帧 = gyro×0.25(3) ｜ 投影重力(3) ｜ shaped cmd(3，不缩放) ｜ (q−default)(16，轮 q 置 0) ｜ dq×0.05(16，轮 dq 保留) ｜ last_raw_action(16) |
| 记忆 | `memory[4]` 初值 `[0,0,0,0]`（s=0 flat），之后逐帧喂 `next_memory`（不重写 s）|
| 动作 | 腿 `q_target = default + [0.125,0.25,0.25]×a`；轮 `dq_target = 5.0×a`，现场限幅 ±8 rad/s；raw action clip ±100 |
| 增益 | 腿 55/2；轮 0/**1**（y21 是 kd1）|
| 指令包络 | vx ±0.40 ｜ vy ±0.20 ｜ wz ±0.40；指令整形 accel 4/3/6、decel 5/3/6（整形后的 cmd 才进 obs）|
| 倾倒停止 | gravity_z > **−0.53**（≈58°）→ PASSIVE |
| 默认站姿/关节序 | 与现有 CANON 完全一致（FL/FR/RL/RR×(hip,thigh,calf)+4 轮；-0.15/0.15、0.60、−1.20）|

**代码**：`as2w_fsm.py` 新增 `FlatWalkY21`（`FLATWALK` 现指向它）；`load_policy_mem` 处理
2 输入（obs/memory）+ 2 输出（action/next_memory）；`FlatWalk` 保留为 `FLATWALK_OLD`（key 2 走 y21）。
FSM 对 FLATWALK 应用 y21 包络（vx 0.4 / vy 0.2 / wz 0.4）与倾倒门（upright<0.53 或 gz>−0.53 → PASSIVE）。

**键盘组合**：W/S = vx ±0.4，A/D = vy ±0.2，Q/E = wz ±0.4；**可同时按组合**（vx+vy+wz）。
单轴松开 0.1 s 停；组合指令松开 0.6 s 停（方便"按住 W 再按 D/Q"合并）。space 立即清零。

**实测（MuJoCo，20 Hz 控制 × 50 Hz 物理）**：

| 指令 | vx 实测 | vy 实测 | wz 实测 | up_min | 结果 |
|---|---|---|---|---|---|
| (0.4, 0, 0) | +0.419 | 0.000 | +0.007 | 1.000 | ✅ |
| (−0.4, 0, 0) | −0.340 | 0.000 | +0.006 | 1.000 | ✅ |
| (0, 0.2, 0) | −0.007 | +0.163 | −0.040 | 1.000 | ✅ |
| (0, −0.2, 0) | −0.021 | −0.154 | +0.016 | 1.000 | ✅ |
| (0, 0, 0.4) | +0.023 | −0.025 | +0.335 | 1.000 | ✅ |
| (0, 0, −0.4) | +0.006 | +0.027 | −0.398 | 1.000 | ✅ |
| **(0.4, 0.2, 0.4)** | **+0.422** | **+0.211** | **+0.374** | **1.000** | ✅ 组合 |
| (0.3, 0.15, 0.3) | +0.311 | +0.134 | +0.275 | 1.000 | ✅ 组合 |
| (0.4, −0.2, −0.4) | +0.428 | −0.153 | −0.404 | 1.000 | ✅ 组合 |
| (0.3, −0.15, 0.3) | +0.326 | −0.103 | +0.321 | 1.000 | ✅ 组合 |

- 零指令进入 FLATWALK：3 s 原地站立（up 1.000，z 0.450~0.453，speed ≤0.081）✅
- 零指令 0.3 s 后自动回 FACTORY_STAND（up 0.997~0.999）✅
- 全程 upright ≥ 0.996，z ≈ 0.45，无摔倒。

**注意**：该包为 `DRY_RUN_ONLY`（部署方草稿，非训练方签发的 READY 包）；以上是 MuJoCo 验证，
不代表实机通过（`AGENTS.md` §1.3）。本地副本：`policies/y21.onnx`、`policies/y21_deploy.yaml`、`policies/y21_controller.cpp`。

### 2026-12-15（二）碰撞实体化（不允许穿模）+ 接入真实实验室楼梯 real_course

#### 1) 修复：之前只有 `ground` 平面会碰撞，其余地形全是"幻影"
`Sim.__init__` 旧的掩码把 `ground` 设为 (contype=1, conaffinity=1)、其余 geom 全设为 (2,1)，
而机器人也是 (2,1) → **机器人对 sand/mud/障碍/斜坡/楼梯/墙 一律无接触**（穿模的根因）。

新掩码（bit: 1=terrain, 2=robot links, 4=wheels；显式 `contype=0&conaffinity=0` 的视觉件保持纯视觉）：

| 类别 | contype | conaffinity | 效果 |
|---|---|---|---|
| terrain（所有非机器人 geom）| 1 | 1\|2\|4 = 7 | 与机器人/轮/其他地形都碰 |
| robot links（机身/hip/thigh/calf/JT128）| 2 | 1\|4 = 5 | 只碰地形 + 轮子；**腿-腿自碰撞仍关闭**（与训练合同一致）|
| wheels（4 个 foot 体）| 4 | 1\|2 = 3 | 碰地形 + 腿；轮-轮不碰 |

另：场景里用 MuJoCo 默认软接触（solref 0.02 1）的 geom 统一收紧到 `0.007 1`。

**验证**：
- 撞墙：机器人走到 y=5.72 停住（墙前缘 5.92、机身半长 0.21）✅ 不穿墙
- 撞 10 cm 台阶：停在 y=0.52（台阶前缘 0.70、前轮 0.73）✅ 不穿台阶
- y21 走路最深穿透 1.5–3.7 mm；后空翻/侧空翻仍正常（up→1.00，回 FACTORY_STAND）✅

#### 2) 真实实验室楼梯资产：`real_course/as2w_real_course.xml`
- 4 级台阶 **17/15/15/13 cm**、踏面 0.30、平台 0.60、3 m 下坡；来源 P3 `as2w-evalmj-20261209/him/func_accept`
- 改动仅 2 处：`base_link` 改为可碰撞（原为纯视觉）、`timestep` 0.005→0.0025（减瞬时穿透）
- meshes 复用 `flat/meshes`（P3 上软链，逐字节一致）
- **y21 平地策略 vx=0.30 实测能自己爬上 4 级台阶 → 平台 → 走下坡**：
  up_min 0.911、平台 z≈1.01、最深穿透 7.5 mm（原 0.005 时刻 13.3 mm）
- 视频：`videos/stairs_y21.mp4`（18 s, 960×540, 50 fps）

**启动**：
```bash
cd /home/robot/as2w_fsm
./run.sh --model real_course/as2w_real_course.xml      # 按 2 / W 开始走
```
说明见 `real_course/README.md`。`DRY_RUN_ONLY`：仅 MuJoCo 展示，不代表实机。


#### 场景切换（GUI 内）
- 键盘 **`X`**：`flat/as2w_terrain.xml`（平地+障碍）↔ `real_course/as2w_real_course.xml`（真实实验室楼梯 4 级 17/15/15/13 cm）
- 命令行：`./run.sh --scene stairs` 或 `./run.sh --scene terrain`（默认 terrain）；`--model <path>` 可指定任意场景
- 切换会重建仿真（sim/skills/FSM/相机），回到 FACTORY_STAND、清空指令；相机距离在楼梯场景自动拉远到 3.4
- 已实测：GUI 启动 terrain → 按 X 切到 real_course → 按 W 行走 → 再按 X 切回 terrain，全部正常


### 2026-12-15（三）场景合并：平地地形 + 真实实验室楼梯 同一场景

**默认场景 = `flat/as2w_terrain_lab.xml`（`--scene combined`）**：
在 `as2w_terrain.xml` 基础上加入真实实验室楼梯（橙色），位置 **y = −3.0、x = 1.15→5.6**：

| 物件 | geom 名 | 尺寸/位置 |
|---|---|---|
| 4 级台阶 | `real_step_1..4` | 17/15/15/13 cm，踏面 0.30，宽 1.2 m |
| 平台 | `real_platform` | 高 0.60 m，x=2.4 |
| 3 m 下坡 | `real_ramp`（mesh）| x=2.6→5.6，高 0.60→0 |
| 起点标记 | ~~`lab_start`~~ | 绿垫 (0.55, −3.0) —— **2026-12-16 已删除**（旧 Z 瞬移落点标记，见文末 (六)） |

- 物理沿用 terrain 场景：torque 电机 + 腿 PD 55/2、轮 0/1、800 Hz 物理 / 50 Hz 控制
- 楼梯 geom 用 `condim 4 / friction 1.0 / solref 0.007`，与 terrain 里原有分区（沙/泥/水/障碍/斜坡/旧台阶/墙）并存
- 相机：默认 2.8（combined）/ 3.4（stairs-only）/ 2.6（terrain-only）

**快捷键新增**：
- `X`：场景循环 `combined → stairs(real_course) → terrain → combined`
- `Z`：瞬移到实验室楼梯起点（combined/terrain 场景 → (0.55,−3.0)；stairs-only → 原点）
- `Y`：瞬移回原点
- 命令行：`--scene combined|terrain|stairs`（默认 combined）；`--model <path>` 仍可指定任意 XML

**实测（combined 场景，y21，50 Hz）**：

| 指令 | 结果 |
|---|---|
| Z 瞬移到楼梯起点 → `W`（vx 0.4）| 上 4 级台阶 → 平台 → 下坡 → 落地继续走；up_min 0.926，z_max 1.013，最深穿透 7.1 mm ✅ |
| 同上 vx 0.30 | ✅ up_min 0.916，z_max 1.015，穿透 6.6 mm |
| 原点 `W` | 平地/沙地正常行走 ✅ |
| 撞墙 / 撞台阶 | 被挡住（不穿模）✅ |
| GUI 全流程 | 启动 combined → Z → W 爬楼 → space → Y 回原点 → X→stairs → X→terrain，全部正常 ✅ |

- 截图：`videos/combined_scene.png`（橙色楼梯 + 分区地形同框）
- XML 本地副本：`flat/as2w_terrain.xml`、`flat/as2w_terrain_lab.xml`（meshes 仍在 P3 `/home/robot/as2w_fsm/flat/meshes`）


### 2026-12-15（四）场景归一：只剩一个统一场景，不再切换

按需求去掉场景切换，FSM 固定加载 **`flat/as2w_scene.xml`**（= 平地分区地形 + 真实实验室楼梯同屏）：

- **删除**：`--scene` 参数、`X` 场景切换键、切场景时的重建逻辑
- **保留**：`--model` 仍可显式指定别的 XML（调试用，默认不传即统一场景）；`Z`/`Y` 瞬移保留
  - `Z` → 实验室楼梯起点（绿垫 0.55, −3.0）
  - `Y` → 原点
- 相机距离固定 3.0
- 旧场景文件保留作历史：`flat/as2w_terrain.xml`（旧纯地形）、`flat/as2w_terrain_lab.xml`（与 scene 内容相同）、`real_course/`（原始实验室场景资产）
- 实测（GUI pty）：默认启动 `flat/as2w_scene.xml` → `Z`→(0.55,−3.00) → `W` 爬楼 → space → `Y`→(0.0,0.0) → `X` 无任何反应（功能已移除）→ `W` 平地行走 ✅


### 2026-12-15（五）平地策略升级为 Y22-r1 统一模型（y22_kd1.onnx）

**来源**：`C:\Users\YuTao\Documents\ChatGPT\as2w\Y22-r1.zip`（AS2W-Y22 / y22_kd1.onnx，
sha256 `ac6babd641adf527fa3ab30075080c34f8a9f27ce3f26b8fcd1ac09c92bb26ff`，与 summary.txt 首行、MANIFEST.json 一致）。
已复制到 `policies/y22_kd1.onnx`（连同 `y22_deploy.yaml`、`y22_README.md`）。`policies/y21.onnx` 保留。

**合同（deploy.yaml + README + build22.py + mj/mj_strict.py）**：

| 项 | Y22-r1 |
|---|---|
| 观测/动作 | 342 (6×57 最新在前) + memory[4] → action[16] + next_memory[4]（与 Y21 相同帧布局）|
| 帧 57 | gyro×0.25 ｜ 投影重力 ｜ **物理量 vx/vy/wz（不缩放）** ｜ (q−default)(16，轮 q=0) ｜ dq×0.05(16，轮保留) ｜ last_raw_action(16) |
| memory[4] | `[0,0,armed,s]`；**s = -145 斜坡/平坡三轴（默认）｜ -81 LEGMODE14 上楼 ｜ 0 Y21 平地**；每帧回传 next_memory；换模式 = 重新 [0,0,0,s] |
| 动作 | raw clip ±100；腿 `default + [0.125,0.25,0.25]×a`；轮 `5.0×a`（现场保护 ±8）；腿 55/2，轮 0/**1** |
| 斜坡支路 | s=-145 内置重力投影/横移/角速度补偿（图内）；**横移时另加机身速度 PI 反馈**（lateral.py：滤波 .85/.15、Ki[.021,.035,.028]、Kp[.24,.35,.25]、目标限 ±[.65,.4,.65]）|
| 倾倒门 | tilt > 58°（gravity_z > -0.53）→ PASSIVE |
| 楼梯支路 | s=-81 为 LEGMODE14 m500 上行专家 + 图内停车交接（vx<0.05 切 flat 停车支路）|

**FSM 改动**：
- `FlatWalkY21` → **`FlatWalkY22`**（别名 `FlatWalkY21` 保留）：支持 memory mode / 重 arm / 横移速度 PI 反馈 / 自带指令整形（`OWN_SHAPER`，FSM 只做包络裁剪）
- `--flat-policy {y22,y21,old}`（默认 y22）；`--mode {slope,stairs,flat}`（默认 slope=-145）；`--no-lateral-feedback`
- 键 **`V`**：循环模式 `slope(-145) → stairs(-81) → flat(0)`；`Z` 跳楼梯起点并自动切 `stairs(-81)`；`Y` 回原点并切回默认模式
- 反馈使用**仿真真值机身速度**（与 lateral.py 一致）；实机需速度估计，故默认仅用于仿真
- 已通过本地单元测试（假 sim/假 policy：帧布局、history 复制、memory/re-arm、PI 反馈、整形、动作缩放）

**待 P3 验证**（当前工作站不在 <P3-LAN> 网段，P3 不可达；回网后执行）：
```bash
# 上传：as2w_fsm.py / verify_y22.py / y22_kd1.onnx
cd /home/robot/as2w_fsm && /home/robot/venvs/mujoco/bin/python verify_y22.py
```
脚本输出：A) 平地 5 配置×6 命令跟踪表；B) 楼梯 3 模式爬楼；C) 下坡 3 命令 × 反馈开/关；D) y21 对照。
验收线：平地/斜坡三轴误差 ≤(0.10, 0.08, 0.10)；tilt ≤58°；楼梯能上平台；下坡不掉。


#### Y22 自动模式（位置+指令）与 P3 验证结果（2026-12-15 实测）

自动模式（`auto_mode`，默认开；`--no-auto-mode` 关闭，`V` 切手动并循环）：

| 区域 | 条件 | Y22 模式 s |
|---|---|---|
| 实验室走廊（x 0.45–6.05, \|y+3\| ≤ 1.25；进模式后滞回 0.35–6.35 / ≤1.55）| 平台前 x<2.30 且**前进 vx>0.05** | **-81 上楼专家** |
| 同上 | 已在上楼模式 | 保持 -81（松键由图内停车支路保持；按 S 反退才回 0）|
| 同上 | x>2.55（平台+下坡）| **-145 斜坡三轴** |
| 其它（原点/平地/障碍区/地形斜坡板）| — | **0 Y21 平地** |

`verify_y22.py`（P3 实测，50 Hz）：

| 项 | 结果 |
|---|---|
| 平地跟踪 `auto`（=s0）6 命令 | **6/6 PASS**：vx 0.399(0.001)、vy 0.178(0.022)、wz 0.325(0.075)、组合(0.4,0.2,0.4)→(0.424,0.221,0.381)、组合(0.4,-0.2,-0.4)→(0.373,-0.136,-0.383) |
| 手动 s=-145 平地 | 5/6（组合 (0.4,-0.2,-0.4) 误差大 → 平地用 s0 更好）|
| y21 对照 | 6/6 PASS（与 auto(s0) 基本一致）|
| 实验室楼梯 `auto`（teleport→W 16 s）| z_max 1.044、up_min 0.906、自动切换 stairs@0.52→slope@2.55→flat@6.35，爬完平台下坡继续走 ✅ |
| 楼梯模式对照 | stairs(−81) 爬上✅；flat(0) 也爬上；slope(−145) 卡在第 1 级 ❌ |
| 下坡直线 | err=(0.014,0.000,0.002)、up_min 0.978 ✅ |
| 下坡 3 轴小组合（fb 开）| (0.3,0.1,0)→err(0.067,0.011,0.005)； (0.3,0,0.2)→err(0.047,0.022,0.084) ✅ |
| 下坡大幅横移 (0.2 m/s) | 1.2 m 宽坡道被开出边缘摔落（坡道宽度限制；Y22 官方 guarded 评测在坡上另加了航向/位置反馈）|
| 松键保持 | 楼梯中段松键：原地站住 up 0.952、可再按 W 继续；平台/坡上松键：站住 up 0.987 ✅（**不切 FACTORY_STAND**，避免台阶上 200/4 对称站姿倾倒、坡上滚下）|
| 楼梯前倒退 S | 切回 flat 分支正常倒退 ✅（up 1.000）|
| 地形斜坡板（x3.3–5.1, 12.6°）| flat 模式下通过：z_max 0.891、up_min 0.776、保持直立 ✅ |
| 键盘 GUI（pty 模拟长按）| Z→W 爬楼→auto slope→auto flat→Y→W 平地→X 无反应 全部正常 ✅ |

注意：`--mode` 默认改为 `flat`（仅在 `--no-auto-mode` 或进模式前生效）；`Z` 瞬移自动设 stairs(-81)+auto on，`Y` 回原点设 flat(0)+auto on。


### 2026-12-16 平地策略升级为 Y23 v398 + 单一世界地图（去掉切地形）

**来源**：`C:\Users\YuTao\Documents\ChatGPT\as2w\AS2W-Y23\AS2W-v398-SIM.zip`（165.5 MB）
→ `policies/v398.onnx`（sha `27fa83f8…`，与 deploy.yaml/MANIFEST 一致；v346 基线 `983def5b…` 存 `policies/v346.onnx`）。
`SIM_ONLY`、`motion_gate=CLOSED`、8 项正式验收 0/8；已知缺陷保留（楼梯中途停车风险、斜入带转向跌落 12/96、后轮受阻修正仅改善一个配对工况、长程需图外航向辅助且初始航向已知）。

**运行时合同**（deploy.yaml + actual_runtime_flags.json + novel398.py/conf_route.py）：
| 项 | 值 |
|---|---|
| 观测/记忆 | 342 (6×57 新→旧) + memory[4] → action[16] + next_memory[4]；**memory 初值全零**；每帧回传 next_memory；**模式切换在图内自动完成（无手动 s）** |
| 帧 57 | gyro×0.25 ｜ 投影重力 ｜ [vx,vy,wz] 不缩放（**当前帧 wz 加航向辅助修正**）｜ (q−default)(16，轮 q=0) ｜ dq×0.05(16，含轮) ｜ **上一拍 raw action**(16) |
| 动作 | raw 原样回灌；`scaled = clip(raw*[.5,1,1]×4+[.5]×4, ±100)`；腿 `default + 0.25*scaled`；轮 `10*scaled`；腿 55/2、轮 0/1 |
| 航向辅助（图外）| 参考航向 ref 由指令 wz 积分；修正 = clip(4*(ref−heading), ±0.25)（mem[0]==0 且 |mem[1]|≤100；或 0.5*err ±0.08 当 0<mem[0]<60）；加到当前帧 wz；vx_cmd≤0.17 时关闭。仿真用真值 yaw（包内用陀螺+重力偏置标定）；`--no-heading-assist` 关闭 |
| 停止 | 零指令保持 FLATWALK（图内停车/保持；**不切 FACTORY_STAND**）；按 8 可强制站姿 |
| 倾倒门 | tilt>58°（gravity_z>-0.53）→ PASSIVE |

**单一世界地图 `flat/as2w_scene.xml`**（14×12 m，边界墙；不再有 Z/Y/V 切换/瞬移，只此一张）：
- 平整区 + 沙/泥/水池 + 小障碍（obs1–5，圆柱/矮墙）
- 真实实验室楼梯：4 级 17/15/15/13 cm + 平台 0.60 + 3 m 下坡（y=−3.0；旧绿垫标记 12-16 已删，起点按 0.55,−3.0 计）
- 新增楼梯 B：小碎障入口（1/2.5/1.2/1.8 cm）+ 6/12/18 cm 台阶 + 24 cm 平台（y=−2.0）
- 新增楼梯 C：小碎障入口 + 8/16/24 cm 台阶 + 32 cm 平台（y=−6.2）
- 旧石阶：10/20/30 cm（x=−4.2，沿 +y）
- **碎石子路**：y=7.2–9.6（宽 2.4 m，长 21 m）：170 颗小石子（r 1.2–3.4 cm）+ 14 颗大卵石（r 4–5.8 cm），下方碎石底板
- **圆锥斜坡**：4 个圆锥（R/H：1.8/0.45、1.4/0.40、1.6/0.40、1.2/0.30），位于 (7.8,2.5)/(7.8,5.3)/(−7.5,2.8)/(−7.5,6.0)，任意方向可上
- 相机：overview / overview_lab / overview_gravel / overview_cones / overview_flights

**代码改动**：
- 新增 `FlatWalkY23`（`FLATWALK` 默认策略 `--flat-policy v398|y22|y21|old`）；`HOLD_ON_ZERO=True`
- 删除：`Z/Y` 瞬移键、`V` 模式键、`--mode`、`--no-auto-mode`、位置自动模式逻辑（v398 图内自动切）
- 新增 `--no-heading-assist`；`verify_v398.py`（A 平地 7 命令 / B 停-起 / C 转向+直行航向辅助开对比 / D 实验室楼梯含中途停车 / E 新楼梯 B/C / F 碎石路 / G 圆锥 5 组 / H 旧石阶 / I 倒车）
- 本地单元测试（假 sim/假 policy）通过：帧布局/首帧重复/raw 动作回灌/memory 回传/动作缩放与 ±100 截断/航向辅助（阈值、参考积分、仅当前帧）/关闭开关

**待 P3 验证**（工作站当前不在 <P3-LAN>，P3 不可达；回网后执行）：
```bash
# 上传 as2w_fsm.py / verify_v398.py / flat/as2w_scene.xml / policies/v398.onnx
cd /home/robot/as2w_fsm && /home/robot/venvs/mujoco/bin/python verify_v398.py
./run.sh    # 单一地图；W/S A/D Q/E；8 站姿 2 平地 1 起身 6 后空翻 f 侧空翻 t SPIN ...
```


#### P3 实测结果（2026-12-16，`verify_v398.py`，50 Hz；地图 249 geoms）

**地图修正（首轮测试发现后已改）**：① 楼梯 B/C 平台后加下坡道（B: 0.24 m 高、2 m 坡 6.8°；C: 0.32 m、2 m 坡 9.1°），否则直行下平台 24/32 cm 会翻；② 圆锥 1/2 原本重叠（cone1 y0.7–4.3 与 cone2 y3.9–6.7 相叠），已分开为 (7.8,2.2)/(7.8,5.6)/(−7.5,2.6)/(−7.5,5.8)；首轮"cone 飞天"是测试点把机器人**放在另一个圆锥内部**导致初始深穿透，不是控制器问题。

| 项 | 命令/场景 | 结果 |
|---|---|---|
| A 平地跟踪 | (0.4,0,0) | v=(0.407,0.001,−0.002) err=(0.007,0.001,0.002) ✅ |
| | (−0.4,0,0) | v=(−0.343,−0.003,0.007) err=(0.057,0.003,0.007) ✅ |
| | (0,0.2,0) | v=(−0.026,0.251,−0.005) err=(0.026,0.051,0.005) ✅ |
| | (0,0,0.4) | v=(0.009,−0.043,0.339) err=(0.009,0.043,0.061) ✅ |
| | (0.4,0.2,0.4) | v=(0.440,0.237,0.394) err=(0.040,0.037,0.006) ✅ |
| | (0.4,−0.2,−0.4) | v=(0.224,−0.219,−0.405) err=(0.176,0.019,0.005) ⚠ vx 偏慢（唯一超差） |
| | (0,0,0) 从站姿 | 保持 FACTORY_STAND，v=0 ✅ |
| B 停/保持/再起 | W 4 s → 0 3 s → W 3 s | 停后末 1 s \|v\|=(0.009,0.003,0.004)、up 0.996；再起 +0.438 ✅（状态保持 FLATWALK） |
| C 转向+直行 | W2s→(0.4,0,0.4)1s→W5s | 转后 yaw 0.385；末 4 s yaw 漂移 0.007（辅助开）/ −0.001（关），均稳；up 0.998 ✅（仿真无陀螺漂移，辅助开关差别小；真机漂移时辅助兜底） |
| D 实验室楼梯 | (0.55,−3) W 16 s | 爬完 4 级+平台+下坡：z_max 1.050、up_min 0.907、end (7.24,−2.95) ✅ |
| | 中段停 2.5 s | 停在台阶 z=0.65 站住：\|v\|≈0.002、up_min 0.954、state FLATWALK ✅（不切站姿、不摔） |
| | 再按 W 11 s | 续爬+下坡：up_min 0.924、end x=6.20 ✅ |
| E 楼梯 B（6/12/18→24） | (−10.6,−2) W 13 s | z_max 0.697、up_min 0.942、end (−5.55,−1.93) 下完坡 ✅ |
| E 楼梯 C（8/16/24→32） | (−10.6,−6.2) W 13 s | z_max 0.776、up_min 0.972、end (−5.53,−6.09) ✅ |
| F 碎石路 | (−4,8.4) W 16 s | v=(0.417,0.005,0.002)、err=(0.017,0.005,0.002)、y 漂 0.05 m、up_min 0.999（最大倾角 1.9°）、end (2.53,8.45) ✅ |
| G 圆锥 1 | (7.8,−0.3) 朝 +y W 9 s | 上锥：up_min 0.986、z_max 0.826、end (7.79,3.33,0.63) ✅ |
| G 圆锥 2 | (5.0,5.6) 朝 +x W 9 s | up_min 0.983、z_max 0.767、end (8.68,5.61,0.61) ✅ |
| G 圆锥 3 | (−7.5,0) 朝 +y W 9 s | up_min 0.986、z_max 0.777、end (−7.51,3.64,0.60) ✅ |
| G 圆锥 1 侧向 | (4.8,2.2) 朝 +x W 9 s | up_min 0.987、z_max 0.826 ✅ |
| G 圆锥 4 | (−9.8,5.8) 朝 +x W 9 s | up_min 0.986、z_max 0.680、end (−6.28,5.81,0.47) 越锥 ✅ |
| H 旧石阶 10/20/30 | (−4.2,0) 朝 +y W 7 s | 上到 3 级：up_min 0.972、z_max 0.709、end (−4.15,2.30) ✅ |
| I 倒车 | (0,0) S 3 s | v=(−0.369,0.001,0.009) err=(0.031,0.001,0.009) ✅ |
| 键盘 GUI（pty 模拟长按） | W3.5s→S1.5s→A1.5s→E0.8s→W2s→8→2→W1.5s→z/y/v | 正常运行；日志 1323 行仅 FLATWALK/FACTORY_STAND 两态、up_min 0.982、x −0.02..2.02、y −0.20..0.42；z/y/v 无反应（已移除）✅ |

**产出**：`videos/world_overview.png`、`world_overview_{lab,gravel,cones,flights}.png`、`world_v398_montage.jpg`、`world_{lab,gravel,cone,flightB}.mp4`、`make_world_videos.py`。
**复跑**：`cd /home/robot/as2w_fsm && /home/robot/venvs/mujoco/bin/python verify_v398.py`；`./run.sh`（DISPLAY=:1）。

**仍未过/注意**：① 平地组合命令 (0.4,−0.2,−0.4) vx 只到 0.224（0.4 目标的 56%）——v398 已知动态跟踪弱项（包内 regular/fast/dynamic 跟踪在 0.6–0.86）；② 长程斜入转向跌落 12/96、楼梯中途停车风险等包内缺陷未复现排除（本次短程全部直立通过）；③ 地图上楼梯 B/C 平台后坡道较窄（1.6 m 宽）且无护栏，用户侧向冲出仍可能掉下；④ 航向辅助用仿真真值 yaw（真机需按包内陀螺+重力偏置标定），且辅助≠防跌落。


### 2026-12-16 加入手柄控制（P3 上的 PS5 DualSense）

**硬件**：P3 USB 接 `054c:0ce6 Sony DualSense Wireless Controller` → `/dev/input/event19`（`robot` 用户经 udev uaccess ACL 可读；同手柄的 event20/21 无摇杆/按键能力，自动识别会跳过）。

**实现**（`as2w_fsm.py` 内嵌 `Gamepad` 类，**纯 Python evdev，无 python-evdev/pygame 依赖**）：
- 直接读 `/dev/input/event*`（`struct input_event` 24 B + `select` + `fcntl.ioctl` 能力探测）；守护线程读事件，主循环每拍取 `command()` + `take_actions()`。
- 自动识别：要求 `ABS_X/ABS_RX/BTN_SOUTH/HAT0X` 能力 + 名称含 dualsense/sony/pad/...；支持热插拔重连；`--gamepad-dev PATH` 指定；`--no-gamepad` 关闭；`--gamepad-debug` 打印原始事件；`--gamepad-test SECS` 只监视手柄（不开 MuJoCo）。
- 与键盘共存：摇杆有输入时覆盖速度指令并刷新按键活跃时间；松开 0.1 s 后归零；键盘 W/S/A/D/Q/E、space、8/2/... 照常工作。检测到真实手柄时自动启用（`/pad` 行会打印名称与映射）。

**映射（DualSense evdev；死区 0.12；左/右摇杆比例）**：

| 输入 | 作用 |
|---|---|
| 左摇杆 上/下 | vx +0.40 / −0.40（比例）|
| 左摇杆 左/右 | vy +0.20 / −0.20（比例；右 = 右移 = −vy）|
| 右摇杆 左/右 | wz +0.40 / −0.40（比例；右 = 右转 = −wz）|
| R2（>0.3）| 加速：vx×1.5，上限 +0.60 |
| L2（>0.3）| 慢速/精细：三轴 ×0.4（vx 0.16 / vy 0.08 / wz 0.16）|
| ✕ Cross / PS | 停止（清速度 + 压制手柄 0.3 s，等同 space）|
| ○ Circle | FACTORY_STAND（官方站姿，等同 8）|
| △ Triangle | GETUP（起身，等同 1）|
| □ Square | FLATWALK（平地行走，等同 2）|
| L1 / R1 | **SIDEFLIP（侧空翻，f）** / **BACKFLIP（后空翻，6）** |
| R3 / L3 | （不使用，按下无动作）|
| D-pad ↑ / ↓ / ← / → | 小动作 jump（9） / sit（3） / twist（5） / shake（4）|
| Select（Create）| PASSIVE（卸力，等同 0）|
| Start（Options）| reset（回原点站姿，等同 R）|

**P3 实测**：
- 真实 DualSense：`./run.sh` 自动识别 `Sony … DualSense … @ /dev/input/event19`，静止时无任何动作；同时键盘 W→走、space→停、8→站、0→PASSIVE 均正常。
- 虚拟手柄（`pad_sim.py` 经 `/dev/uinput` 造同款设备并脚本化回放；`./run.sh --gamepad-dev /dev/input/event22`）：日志 2246 行，状态仅 FACTORY_STAND / FLATWALK / TRICKS / SPIN，时间线：
  - 左摇杆前推 → cmd vx=+0.40，x 0→0.20；松开 → cmd 0，停住（x 0.20→0.23 滑停）
  - 左摇杆右推 → cmd vy=−0.20，y 0.01→−0.22；右摇杆右推 → cmd wz=−0.40
  - 前推+R2 → cmd vx=+0.60（0.9 s 走 0.35 m）；反向+L2 → cmd vx=−0.16（0.8 s 退 0.09 m）
  - ✕ 停 → ○ 站（FACTORY_STAND）→ □ 走（FLATWALK）→ 前推 0.40
  - D-pad↑ jump：TRICKS 1.48 s → FACTORY_STAND，up_min 0.99，站住（x 0.84→0.76）
  - L1→SIDEFLIP：2.18 s，up_min −0.923（完整侧翻），落回 FACTORY_STAND 直立（侧翻向机器人左侧位移约 1.4 m）
  - Start 复位后 R1→BACKFLIP：1.54 s，up_min −0.995（完整后翻），落回 FACTORY_STAND 直立（−0.13,−0.04 原位附近）
  - L3/R3 按下：原始按键事件已到达（`type=1 code=0x13d/0x13e`），但无 `[pad]` 动作、无状态变化（已去掉）
  - 按键日志全部对应：`[pad] cross -> stop` / `circle -> stand` / `square -> walk` / `d-pad -> jump` / `l1 -> sideflip` / `r1 -> backflip` / `start -> reset`
- 独立测试（无手柄）：BACKFLIP 1.54 s→FACTORY_STAND 站住（up_min −0.998）；SIDEFLIP 2.18 s→站住（up_min −0.920）；TRICKS sit/twist/jump 正常回站。
- 说明：SIDEFLIP 会向机器人左侧位移约 1.4 m（技能本身特性），BACKFLIP 基本原地；连做两招时若侧翻落点旁有障碍会撞到（曾出现侧翻落到 obs1 旁、紧接后翻撞障碍→PASSIVE→GETUP 自动起身），请留 1.5 m 空地或先 Start 复位。
- 本地（Windows）单元测试：`test_gamepad_unit.py` 覆盖死区/比例/方向/加速/慢速/D-pad/按键派发全部通过。

**已知注意（均为原有行为，非手柄引入）**：
1. SPIN 退出段会倾倒（README 前文已记录：靠 PASSIVE→GETUP 或 Start 复位兜底）——SPIN 现在只能用键盘 `t` 触发（手柄 L1 已改为侧空翻）。
2. `shake` 小动作 6.2 s 播完回站时也会倒（对应键盘 4 / D-pad→；其余 sit/twist/jump 正常）。
3. 200/4 官方站姿若停在 4 cm 沙地边缘或台阶边沿会倾倒（测试中 jump 小动作后退到沙地边缘后触发）——手柄开时避免把机器人停在台阶/沙地边缘；倾倒了按 △ 或 ○/□ 可恢复。
4. 未接手柄 / `--no-gamepad` 时行为与纯键盘版本完全一致。

**用法**：
```bash
cd /home/robot/as2w_fsm
./run.sh                       # 图形界面；自动识别 DualSense（插着就能用）
./run.sh --no-gamepad          # 纯键盘
python as2w_fsm.py --gamepad-test 5   # 只监视手柄 5 s（看轴/按键事件），不开 MuJoCo
# 无实物手柄时演示：终端 A（需 root 建 uinput 虚拟手柄）：
sudo python3 pad_sim.py --pre 7
# 终端 B：
./run.sh --gamepad-dev $(cat pad_sim.dev)
```


### 2026-12-16（二）加速修复 + 默认视角对准实验室楼梯

**问题 1：加不了速**。原因：`FSM.shape` 对 OWN_SHAPER 技能仍按旧平地包络 `[0.40, 0.20, 0.40]` 裁剪，手柄 R2 加速（当时 ×1.5→0.60）和键盘都被裁回 0.40，所以车速锁死在 ~0.44 m/s（v398 在 0.4 指令下已达 0.438，再大指令也没用）。
修复：
- `FlatWalkY23.LIMITS = [0.80, 0.40, 0.80]`（v398 包内 fast346 实测过 vx 0.8/1.2、vy 0.4、wz 0.8）
- 手柄 **R2 加速改为 ×2**：vx 0.4→**0.8**、vy 0.2→0.4、wz 0.4→0.8；L2 慢速仍 ×0.4
- 键盘新增 **Shift+W/S/A/D/Q/E = ×2 加速**（0.8/0.4/0.8）；不按 Shift 仍是 0.4/0.2/0.4
- 移除包络后的实测（P3，v398，平地）：指令 0.4→0.438；0.6→0.602；**0.8→0.747**；1.0→0.913；1.2→1.095 m/s；组合 (0.8,0.4,0.8) 稳定 up_min 0.999；倒车 -0.8→-0.381（倒车本身偏慢，包内如此）
- 虚拟手柄回放实测：R2 段指令 0.80，实际平均 0.59 m/s（含起步 0.2 s 加速段）；键盘 Shift+W 指令 0.80（普通 w 0.40）

**问题 2：看不到实验室楼梯**。地形里**有**实验室楼梯（`real_step_1..4` + `real_platform` + `real_ramp`，在 y=−3.0，起点约 (0.55,−3.0)，出生点右前方 3 m；原绿垫标记 12-16 已删）；之前默认跟随相机 azimuth=135° 是朝 +y 方向（看锥/碎石路/水池），楼梯在相机背后，所以看不到（旧版靠 Z 瞬移过去）。
修复：
- 默认相机 **azimuth=315°**：出生即能看到右侧橙色实验室楼梯（4 级台阶+平台+下坡）
- 鼠标左键拖动可自由旋转视角（跟随相机仍跟随机器人）；`[keys]` 帮助里已注明
- 位置速查：出生点 (0,0) 面朝 +x → **实验室楼梯在右手边（y=−3）**：向右横移（手柄左摇杆右推 / A·D 的 D / `E` 右转 90° 后前进）约 3 m 到楼梯口（y=−3）；碎石路在 **+y 远处**（y≈8.4，朝右转 90° 直走）；楼梯 B/C 在 **左后方**（x≈−9.5, y=−2/−6.2，向左转 90° 走）；圆锥 4 个在 (7.8,2.2)/(7.8,5.6)/(−7.5,2.6)/(−7.5,5.8)


### 2026-12-16（三）速度包络 = v398 权重能力，不再额外限速

按用户要求「按照权重能力做速度包络，不多加限制」：
- 包内 `deploy.yaml: command_envelope = null`（无对外包络）；fast346.csv 实测过的能力上限：**前进 vx 1.2、倒车 -0.8、横移 vy ±0.4、转向 wz ±0.8**，组合 (0.8,0.3,0.6)/(0.8,-0.3,-0.6)/(-0.6,0.25,-0.5)。
- `FlatWalkY23`：`LIMITS=[1.20,0.40,0.80]`、`LIMITS_LO=[-0.80,-0.40,-0.80]`；`FSM.shape` 按非对称上下限裁剪（不再用对称 ±lim）。
- 键盘：**W/S = +1.2 / -0.8，A/D = ±0.4，Q/E = ±0.8**（满键=能力上限，可组合）；去掉 Shift 加速（不再需要）。
- 手柄：**左摇杆比例直达能力上限**（前推满=+1.2、后拉满=-0.8、横移满=±0.4），右摇杆满=±0.8；**L2 慢速 ×0.4**；**R2 不再加速（已移除）**，R2/R3/L3 均为空；其余按键同前。
- 实测（P3，平地/地图）：
  | 指令 | 实际 |
  |---|---|
  | vx 0.4 / 0.6 / 0.8 / 1.2 | 0.438 / 0.603 / 0.747 / **1.095** |
  | vx -0.4 / -0.6 / -0.8 | -0.371 / -0.587 / **-0.795** |
  | vy 0.4 | 0.406 |
  | wz 0.8 | 0.813 |
  | 组合 (1.2,0.4,0.8) / (1.2,-0.4,-0.8) / (1.2,0.4,0) / (1.2,0,0.8) | (1.081,0.293,0.902) / (1.136,-0.319,-0.898) / (0.851,0.393,0) / (1.127,-0.039,0.950)，up_min ≥0.994 |
  | 包内组合 (0.8,0.3,0.6) / (0.8,-0.3,-0.6) / (-0.6,0.25,-0.5) | (0.731,0.288,0.601) / (0.775,-0.328,-0.598) / (-0.624,0.348,-0.531)，up_min ≥0.998 |
  | 倒车组合 (-0.8,0.4,0.8) | (-0.870,0.328,0.801) up_min 0.996 |
- 地形全速实测（1.2）：
  - 碎石路：v=1.095、up_min **0.999** ✅
  - 楼梯 B（碎障+6/12/18→24+下坡）：v=1.093、up_min **0.980** ✅
  - 圆锥 1：1.121、up_min 0.985（直接飞越锥顶）✅
  - 旧石阶 10/20/30：up_min 0.963，能上但变慢（0.42）✅
  - **实验室楼梯 1.2**：能上到平台但很颠（up_min **0.760**，最大倾角约 40°）；0.8 时 up_min 0.908、完整上下坡 ✅ → 楼梯是包内按 0.4 训练的工况，全速属分布外；**强烈建议楼梯/台阶上降到 0.4–0.8**（手柄轻推或 L2 慢速），这不是限制、只是安全提示
  - 虚拟手柄回放：满杆前推 → 指令 1.20；横移 -0.40；转向 -0.80；L2+倒车 → -0.32；D-pad 跳（up_min 0.995）、L1 侧空翻（-0.930）、R1 后空翻（-0.999）均回到站姿 ✅


### 2026-12-16（四）平地策略换成 Y23 v441（AS2W-v441-SIM.zip）

**来源**：`C:\Users\YuTao\Documents\ChatGPT\as2w\AS2W-Y23\AS2W-v441-SIM.zip`（19.9 MB）
- 主图 `policies/v441.onnx`（SHA `5ff6a903…` 与 deploy/MANIFEST 一致）；对照基线 `policies/v439.onnx`（`9724b61e…`）
- 包自检：`sha256sum -c SHA256SUMS` 全 OK；`verify_package.py` → `SIM_ONLY PASS 334 files, ORT max abs 0 motion CLOSED`
- v441 = v439 + **高速首次触发时右前轮归一速度比左前低>0.08 则复用图内镜像分支**（不输入地形/朝向真值）；包内 120 例（14/18/20 cm、0/±10/±15°、0.85/1.0 m/s、碎障入口、四级/八级）：四级 **52/60**（跌倒 6）、八级 **44/60**（跌倒 8）；v439 对照 51/60、40/60
- 已知缺陷（包内声明）：初始方向正负不对称、楼梯中途停车、斜坡故障、高速下楼、真实时延均未放行；`SIM_ONLY / motion_gate=CLOSED`；无 C++/Torch 对拍

**运行时合同（与 v398 同 342+4，但注意图外辅助不同）**：
- `actual_runtime_flags.json`：帧 6 帧新→旧；342 obs + memory[4]；**raw graph，无图外航向辅助**（`grid441.py` 直接喂原始观测）；memory 清零起步、逐拍回传、四维不可手改；动作 `raw*[.5,1,1]*4+[.5]*4` clip ±100 → 腿 `default+0.25*a`、轮 `10*a`；55/2、轮 kd1；控制 50 Hz、包内仿真 200 Hz
- 因此 FSM 里 **v441/v439 默认关闭航向辅助**（`--heading-assist` 可开；v398 旧行为默认开）；其余（包络 vx +1.2/−0.8、vy ±0.4、wz ±0.8；摇杆满量程、L2 慢速、键盘满键；HOLD_ON_ZERO；倾倒门 58°）沿用上一版
- `--flat-policy {v441,v439,v398,y22,y21,old}` 默认 **v441**；启动会打印 `[flat] v441-sim-r1 342/16 kp55/2 wheelkd1 mem`

**P3 实测（mujoco 3.2.3，本机统一地图）**：
- 平地能力（与 v398 同量级）：0.4→0.437；0.8→0.748；1.0→0.914；**1.2→1.094**；倒车 −0.4/−0.8→−0.376/−0.805；vy 0.4→0.404；wz 0.8→0.823；组合 (1.2,0.4,0.8)→(1.081,0.324,0.731)、(1.2,−0.4,−0.8)→(1.153,−0.353,−0.720)、(0.8,0.3,0.6)→(0.734,0.298,0.568)，up_min ≥0.998；停/保持 3 s |v|=0.002、再起 1.118 ✅
- 楼梯 B/C（碎障+6/12/18→24、8/16/24→32+下坡）：0.4 / 0.8 / 1.2 全部通过（up_min 0.943–0.981）✅
- 碎石路 1.2：1.117、up_min 0.999 ✅；圆锥 1 1.2：飞越、up_min 0.985 ✅；旧石阶 1.2：up_min 0.961 ✅
- **实验室楼梯（17/15/15/13，踏面 30 cm）对“助跑距离×速度”敏感**（包内也提示楼梯中途停车/初始方向不对称未放行）：
  - 从 **x≈0（出生点右移 3 m 到 y=−3 后直接前进）**：0.4 / 0.6 / 0.85 **都能上**（up_min 0.86–0.91，到顶下坡）；1.0 会从侧面滑出跑道（up_min 0.86）；1.2 未测（绿垫近距离 1.2 会摔）
  - 从 **0.55 / 0.6 短助跑**（旧绿垫处，助跑仅 0.45 m）：**0.4 / 0.6 卡在第 1 级**（顶住台阶原地）；0.85 停在 1–2 级；**1.0 能上**（到顶下坡，up_min 0.908）；1.2 摔（PASSIVE→GETUP）
  - 建议：**去实验室楼梯时从 y=−3 的 x≤0 开始上；或站到 0.55 处用 1.0 冲；楼梯上不要 1.2**（这是包内工况提示，不是额外限制）
  - （注：以上 (四) 的实验室楼梯数据是在**旧绿垫仍在时**用 v441 测得；绿垫 12-16 已删、v441 之后被 v446–v448 取代；最新结果见 (六)）
- 高速斜入（本机 ±10°/±15°、0.85/1.0 上实验室楼梯/楼梯 B）：本机地图与包内 14/18/20 cm、八级、35 cm 助跑不同，多数会摔（up_min 常 <0.7）；**以包内 120 例为准**
- **官方 120 例在 P3 复跑**（`grid441.py`，/home/robot/as2w_v441_pkg）：P3 是 **mujoco 3.2.3 / ort 1.23.2**，包要求 **mujoco 4.0.1 / ort 1.32.0 / numpy 2.4.2** → 接触轨迹不同：v441 得 **54/120**（四级 21/60、八级 33/60；跌倒 30+20），v439 得 **45/120**（18+27）；**同环境下 v441 仍优于 v439（四级 +3、八级 +6、跌倒更少）**，与包内“v441 优于 v439”方向一致，但绝对值在本机环境不可复现（包内 96/120）。要复现包内数值需在 mujoco 4.0.1 环境跑；本机 FSM 联调仍用现有 3.2.3。


### 2026-12-16（五）v446 上楼入口条件审计 + v447/v448 入口补丁验证

**来源**：`C:\Users\YuTao\Documents\ChatGPT\as2w\AS2W-Y23\AS2W-v446-L28-D6`（v446，L28/D6 替换权重：上行 LEGMODE28 14 张量 + 下行 DOWN6 14 张量，底图 v441）与 `AS2W-v447-L28-D6`（v447 = v446 + 上楼前轮触发增量）。两者均为 `UNEVALUATED`、motion_gate=CLOSED；v446 包 SHA256SUMS/结构可核（`verify_package.py`）。
本会话另做 **v448 = v447 + 原路径滚动门控**（`make448.py` 生成，sha `34967f62…`），并把 v446/v447/v448 接入 FSM：`--flat-policy v446|v447|v448`。

**v446 原入口条件（从 ONNX `else_branch` 反推；轮速归一 0.05；obs[37]/[38]=FL/FR 前轮，[94]/[95]=上一帧前轮，[291]=5 帧前 vx，[6]=vx）**：
- 低速（vx ≤ 0.55）：`keep434 = ~(vx>0.55) & blocked`，`blocked = min(前轮[t-1])<0.025 & min(前轮[t])<0.025` → **前轮连续两帧接近停转**（dq<0.5 rad/s）
- 高速（vx > 0.55）：`impact434 = (avg434>0.31) & contact`，`avg434` = t-3/t-4/t-5 两前轮 6 个归一速度均值，`contact = min(前轮[t])<0.17` → **之前轮速足够高**（avg>0.31≈0.53 m/s）+ 当前接触
- `hit434 = keep434 | impact434`；下游：`ready`(vx[t-5]>0.17 & cool<1)、`possible`(level 或 上仰+后轮堵；|wz|<0.12 & |vy|<0.08)、`rearOk`(后轮和 < 高速 1.52/低速 0.88)、`alignFront/pivot`(前轮差>0.18 走对轴)、`moving`(vx>0.17)、hold/resume（低速 45/38 帧、高速 59/59 帧）、cool=16
- **确认漏检**：前轮短暂减速（0.07~0.25）后直接滚上台阶 → 未连续两帧 <0.025、高速时 avg434 未达 0.31 或前轮只降到 0.17~0.26 → `hit434=0`，不进入爬楼。

**v447 做的事（与要求逐条一致）**：`softHit447 = (avg434>0.08) & (|vx-vx[t-5]|<0.04) & (min(前轮[t]) < min(0.55*avg434, 0.26))`；`frontHit447 = hit434 | softHit447`；其余（原路径、下游门、停车/对齐/镜像/限幅）不动。结构：在 `eitherBlock` 前插入 7 节点 + 3 常量（`minHist447=.08/ratio447=.55/ceil447=.26`），删掉即逐字节回到 v446。

**审计发现的 v446 原有问题（v447 未解决）**：低速从静止起步（vx≤~0.48）时，上一帧轮速=0 → `blocked` 在 vx 刚过 0.17 时即成立 → **0.16 s 处误触发一次上楼**（mem[0]=45 保持 45 拍；`cool` 在 ttl 结束后再锁 16 拍≈0.32 s）。绿垫 0.55 起步 0.4/0.5 m/s 时 0.45 m 助跑约 1.0 s 到台阶，恰落在冷却窗内 → 真正接触被 `ready` 拒绝 → 卡第 1 级。v446/v447 都会；v447 只在 x≤0（助跑≥1 m、到达时间晚于冷却窗）时能补上。
**v448（本会话）**：`roll448 = avg434 > 0.04`；`hit448 = hit434 & roll448`；`frontHit448 = hit448 | softHit447`（+3 节点 +1 常量，删掉逐字节回 v447）。静止起步 avg434=0 被挡掉，冷却不再被占用；soft447 原样保留。

**P3 实测（mujoco 3.2.3，本机统一地图；下表为旧绿垫仍在时的数据，删垫后复测见 (六)）**：
A) 实验室楼梯（17/15/15/13，30 cm 踏面）20 组 approach×speed（x0∈{0.55,0,−0.5,−1.5} × v∈{0.4,0.5,0.6,0.85,1.0}，14 s）：
| 版本 | 上顶 | 卡住 blocked | 停在台阶 | 摔 |
|---|---|---|---|---|
| v446 | 6/20 | 7 | 6 | 1 |
| v447 | 17/20 | 2（仅 0.55 短助跑 0.4/0.5）| 1（0.55 0.85）| 0 |
| **v448** | **19/20** | 0 | 1（0.55 0.85）| 0 |
  v447 修好了 x≤0 的 0.4/0.5 短暂减速入楼（6 例 blocked→CLIMBED）；v448 进一步修好 0.55 短助跑 0.4/0.5 与去掉了误触发，up_min 0.917~0.925。
B) 平地/地形误触发：`flat 0.4 turn` 起步：v446/v447 误触发 1 次（mem0=45），**v448 0 次**；其余（1.2→停、横移、组合、碎石路、圆锥、泥/沙/水、旧石阶）三版一致（旧石阶 trig=2 为正当；`flat 0.8→reverse -0.8` 三版均摔，因测试从泥地(-2,0)起步并倒回泥地，低摩擦+倒车 0.8，属测试点问题）。
C) 高速斜入（本机 lab/flightB，±10/15°，0.85/1.0）：v447 与 v448 完全相同（滚动门控只影响静止起步）；本机几何（短助跑、非 14/18/20 八级）下三版都多数摔，v447/448 部分 +10° 由 on-steps 变 FALL；此组为本机非标工况，以包内 120 例为准。**本机复跑官方 120 例（0.85/1.0）**：v446/v447/v448 均 12/60+20/60（falls 20+8 / 21+7 / 21+7）——本机环境（mujoco 3.2.3 vs 包要求 4.0.1）下与 v446 基线相当、无净退化；低/中速 72 例（0.4/0.5/0.6，14/18，0/±10，rough，4/8）：v446 9/36+20/36 → v447 10/36+20/36 → v448 同 v447（该网格起点离台阶远，误触发窗口在到达前已过期，rolling 门控不影响；v447 消除了 4 个“0 次触发”的漏检 case，也引入若干过触发/摔，净 +1）。

**结论/建议**：入口补丁 v447 符合要求（原路径 + 前轮明显减速入口）；本机额外发现静止起步误触发并给出 v448（= v447 + avg434>0.04 滚动门控），短助跑/绿垫低速入楼由 0/2 变 19/20，且平地起步不再误入楼梯模式。建议采用 **v448**；如需“逐字节保留原触发路径”则用 v447。两者均未做 C++/Torch 对拍与真机；本机环境与包声明环境不同，绝对值不可外推。


### 2026-12-16（六）FSM 平地策略默认改为 v448

- `--flat-policy` 默认：`v448`（`v448-L28-D6 roll-gate` = v446 L28/D6 权重 + v447 前轮明显减速入口 + v448 起始滚动门控）；仍可 `--flat-policy v447|v446|v441|v439|v398|y22|y21|old` 回退。
- 启动日志：`[flat] v448-L28-D6 roll-gate 342/16 kp55/2 wheelkd1 mem`（无图外航向辅助；`--heading-assist` 可开）；`[keys]` 行 2=walk(v448)。
- 冒烟：`./run.sh --headless --cmd 0.4,0,0 --script "FACTORY_STAND:1,FLATWALK:4"`；GUI 直接 `./run.sh`。


### 2026-12-16（六）绿垫（lab_start）是什么、为什么加、已删除

**它是什么**：实验室楼梯入口处那小块**绿色垫子** = `lab_start`，`lab_stairs` body 里的一个 `box`：0.44 m × 0.44 m、高 **1.2 cm**、位置 (0.55, −3.0)、绿色（`startmat`），无其它作用。
**为什么加**：12-15 把真实实验室楼梯（`real_course`）合并进地形场景时，为了方便「跳到楼梯起点」而加的**起点标记**：旧版 `Z` 瞬移的落点就是 (0.55,−3.0)，评测脚本也把机器人放在该点起步，所以叫「绿垫起点」。
它不是真实实验室楼梯的一部分，也不是任何控制必需件。

**为什么删**：现在 `Z` 瞬移早已移除，只剩视觉标记；更重要的是它是个 **1.2 cm 高的凸起**，正好在楼梯助跑段（x 0.33–0.77），相当于在台阶前多了一个人为小坎（把机器人放在 0.55 起步时还会有 1.2 cm 初始穿插/弹起），让「0.55 短助跑」的对比失真。v448 的入口补丁已经把短助跑 0.4/0.5 修好，这个标记没有存在必要 → **已从 `flat/as2w_scene.xml` 删除**（248 geoms，`flat/make_world.py` 同步）。

**删垫后复测 v448（P3，mujoco 3.2.3，20 组 x0∈{0.55,0,−0.5,−1.5} × v∈{0.4,0.5,0.6,0.85,1.0}，14 s）**：

| 版本 | 上顶 | blocked | 停在台阶 | 摔 | 说明 |
|---|---|---|---|---|---|
| v446 | 3/20 | 9 | 3 | 5 | 旧入口条件，短助跑/低速几乎全卡 |
| v447 | 17/20 | 2（0.55 的 0.4/0.5）| 0 | 1（0.55 0.85）| 原入口 + 前轮减速触发 |
| **v448** | **19/20** | 0 | 0 | 1（0.55 0.85）| + 静止起步滚动门控（默认）|

- 上顶者 up_min 0.92–0.93；**x0∈{−1.5,−0.5,0} 全速度 0.4–1.0 全过**；0.55 短助跑 0.4/0.5/0.6/1.0 过，0.85 摔（删垫前是 stuck，属该点的混沌边界，建议短助跑用 0.4–0.6 或从 x≤0 起步）。
- 与删垫前对比：v448 同为 **19/20**（0.55 0.4/0.5 均正常上顶），删掉的只是那个 1.2 cm 凸起/初始穿插；v446 由 6/20 降到 3/20、v447 仍 17/20（差异集中在 0.55 短助跑）。
- 默认推荐操作不变：**在 y=−3 行、x≤0 处起步，vx 0.4–0.6（1.0 也可）上实验室楼梯**；楼梯 B/C 0.4–1.2 均可；楼梯上避免 1.2。
- 同步更新：地图（已删 `lab_start`）、总览图/4 段视频（用 v448、无绿垫重录）、`flat/make_world.py`、本 README；图里原来的绿色小方块不再出现。


### 2026-12-16（七）按 GUI 日志修上楼触发：v449（软入口门控）+ 手柄高速横移抖动过滤；FSM 默认 → v449

**用户反馈**：不同速度上楼梯仍误判/不触发楼梯场景，只有按住 L2（慢速）能稳定上。查了 `motion-20261216-111906.csv`（~140 s）与 `diag_stair_fail.py`（把每个入口门拆开逐拍记录），结论如下：
1. **`direct` 门**（`|vy|<0.08`、`|wz|<0.12`）把真实手柄前推挡掉：日志里前推时 vy 常为 0.04–0.18（杆没完全居中）、少量修正 wz 0.1–0.2 → `possible=level&direct` 失败 → 不触发。v448 的 soft 入口也过 `possible`，同样被挡。
2. **`level` 门**（`|pitch|<0.14`≈8°、`|roll|<0.13`）与高速接触阈值太严：0.85–1.2 m/s 撞第一级（17 cm）时前轮只降到 ~0.27–0.35（未达 drop447 上限 0.26 / impact434 的 0.17），同时机身 pitch 立刻 >0.14 → hit434=0、soft447=0、even possible=0 → 卡在台阶前/推上去倾到 38°。
3. L2 时 vx≈0.44：撞级轻、pitch 小、杆更直（vy 0.04–0.07）→ 能过门 → 稳定；**不是 L2 本身有特权，而是慢速同时绕开了上面两个门**。
4. 另：v448 的 `avg434>0.04` 滚动门控仍保留（静止起步不再误触发）。

**v449 = v448 + 给“前轮明显减速”新入口单独一套可行域**（原 `hit434` 路径与 `possible/direct/level` 原封不动；`ready(vx[t-5]>0.17,cool<1)`、`steady |vx-vx[t-5]|<0.04`、`rearOk`、align/pivot/hold/resume 全部保留）：
```
drop449     = min(front) < min(0.60*avg434, 0.40)
softHit449  = (avg434>0.08) & (|vx-vx[t-5]|<0.04) & drop449
softOK449   = (|wz|<0.45 & |vy|<0.30) & (|roll|<0.30 & |pitch|<0.60)
softCand449 = softHit449 & ready & softOK449
cand        = (beforeRear | softCand449) & rearOk        # 下游不变
```
（14 节点 + 6 常量；删掉可逐字节回 v448；sha `1bda23a2…`）

**另加 FSM 侧输入过滤**（`--no-input-filter` 可关）：手柄高速前进（|vx|≥0.6）时忽略小抖动 **|vy|<0.20、|wz|<0.12**，让高速直线冲楼梯时不被杆的横向/小转向噪声带偏（≥0.2 横移 / ≥0.12 转向仍有效；低速不受影响）。

**P3 实测（v449）**：
- 实验室楼梯 20 组（x0∈{0.55,0,−0.5,−1.5} × v∈{0.4,0.5,0.6,0.85,1.0}，14 s）：**20/20 上顶**（up_min 0.89–0.93；v448 为 19/20、v446 6/20）
- x0=0.2 短助跑速度扫：0.2/0.44/0.6/0.85/1.0/1.2 **全部上顶**（v448 在 0.85、1.2 失败）；x0=0.55：0.44–1.2 全部上顶
- 横向杆噪声：x0=0.2 v=1.2 时 vy=±0.10/±0.14 均上顶（v448 在 vy≥0.10 因 direct 门失败）；vy=0.18 会因**横移把车带出 1.2 m 宽楼梯**而掉（物理/窄楼梯；包内 grid 楼梯宽 2 m）；wz 0.1–0.16 类似会侧向跑偏（触发已正常，是走向问题）
- 平地误触发：清晰平地 0.44–1.0 无触发；**跨过 4 cm 沙/泥板边、2 cm 水床边时会在高速/中速下短暂进入 0.9 s 上楼分支**（步阶状边缘被当作台阶接触；实测不摔、继续走：origin+1.2s 过沙边 up_min 0.99、end x=3.6；mud 边同）；碎石路/圆锥/平地转向/组合/刹车/倒车：无触发（`0.8→倒车` 从泥地起步又倒回泥地的摔倒为测试点问题）
- 官方 120 例（P3, mujoco 3.2.3）：v449 **15/60（4 级）+20/60（8 级）**（v448 12+20；v446 12+20）；低/中速 72 例：v449 **11/36+21/36**（v448 10+20；v446 9+20）→ 小幅净改善
- 斜入 ±10/15° 本机 lab/flightB：多数仍摔（本机 1.2 m 宽楼梯+非 14/18/20 八级，与包内 2 m 宽网格不可比；v448→v449 该组无改善）
- 真实日志重放（`replay_log449.py` on motion-111906）：attempt2 (1.2 m/s 短助跑，v448 无触发卡住) → v449 在 t=37.76s、x=0.74 触发并爬到平台 (z=1.04)；attempt3 → 触发并下完坡；其余段落重放因开环命令与原轨迹分叉不具判定意义
- 冒烟/状态：默认 `--flat-policy v449`，`[flat] v449-L28-D6 soft-gate 342/16 kp55/2 wheelkd1 mem`；`2=walk(v449)`


### 2026-12-16（八）侧空翻/后空翻的 FACTORY_STAND 接入修正 + 连续动作队列（修“连续动作容易失效摔倒”）

**日志证据**（`motion-20261216-112831.csv` 5 个 session，`gui.log`）：
- 失败的 3 次动作共性是**在机器人还在走/还在滑行时按下 L1/R1**：t=55.94 后空翻（触发时 cmd 0.41,0.19、实速 ~0.5 m/s）→ 落地翻滚 up 0.16 → PASSIVE；t=56.60 侧空翻（cmd 0.44→0.03 后 0.08 s 按下，实速仍 ~0.9 m/s）→ 侧向滚倒后停在 WAIT 卡 4 s；t=57.62 后空翻（cmd 1.2 刚松 0.1 s）→ 腾空后仰摔。从静止起的 4 次后空翻/3 次侧空翻全部正常。
- 连续按 L1/R1 会**直接打断正在进行的空翻**（`switch` 无保护，`_reset_legs_to_stand()` 把腾空的腿瞬间复位）→ 摔；同键连按只执行一次（`if name == self.name: return`）。

**修了 5 处**（`as2w_fsm.py`，仅 FSM 层，不动策略/权重）：
1. **入翻前必须停稳并进 FIXED_STAND**：新增 `FSM.request(name)`（主循环 pad/键状态请求全部走它）：请求 BACKFLIP/SIDEFLIP 时先 `flip_arm`，强制 cmd=0 在 FLATWALK 里刹停 → 进 FACTORY_STAND → 静止保持 0.2 s（`FLIP_SETTLE_S`）→ 才起跳。条件：|base v|<0.08、up>0.90、|ω|<1.0。
2. **连续动作队列**：空翻进行中再按 L1/R1 → 入队（最多 5 个），当前空翻结束并交接后逐个执行；空翻进行中的 O/□/△/特技请求忽略（PASSIVE、reset 仍立即生效）；待起跳（armed）时按其它状态键可取消；reset/guard 清空队列；PASSIVE 状态下不 arm。
3. **交接时机**：后空翻落地保持改为**混合完成（0.6 s）且真正站定**（up>0.95、|ω|<1.0、|v|<0.10）后才 `done`→FACTORY_STAND，超时 1.2 s 兜底；侧空翻 DONE 同样加站定条件（up>0.95、|ω|<0.8、|v|<0.10，超时 2.5 s 兜底）；并修掉侧空翻 WAIT 永不退出（加 2.5 s / up<0.25 兜底，且只在 tape 结束后判定，避免翻转中 up 为负时误判）与 h_fault 卡死（改为交接给 FACTORY_STAND/guard，不再永久停在 SIDEFLIP 零增益）。
4. **`entry_q` 轮速混合 bug（关键）**：`FSM.switch` 把 `sim.q16()` 当混合起点，但轮槽是**速度目标**不是位置——旧代码把轮子累计角度当轮速：后空翻后左右轮角度 -2.1/-2.3 vs +3.8/+3.9 → FACTORY_STAND 混合期间轮子左右/前后反向驱动（实测 dq=[-1.4,-1.3,+3.4,+3.5]），机器人扭动、up 掉到 0.85 后倒；走路后轮角 ~4.4 也会让 FACTORY_STAND 不刹停而是缓行。改为**轮槽从 0 起混合**（腿仍从当前位形混合）。
5. **后空翻落地保持增益原本没生效**：`Backflip.step` 只写 `sim.set_gains(120→200/6)`，但 `FSM._blend` 每拍用 `sk.kp/sk.kd`（=55/2）覆盖它（实测 hold 期间 sim.kp=55/kd=2）。改为 hold 写入 `self.kp/self.kd` → 现为 kp 120→200、kd 6、轮 kd 4（与 README 原设计一致）；enter 时复位回 55/2。
6. **O（stand）在行走中按下**：不再直接切 FACTORY_STAND（1.1 m/s 时切会 2.7 s 后倒），改为 `stand_arm`：FLATWALK 里先刹停（实测停距 0.42 m）→ 静止后进 FACTORY_STAND。

**验证**（`test_flip_chain.py`，起点 (6,−8) 空地，50 Hz 循环喂 cmd + request）：
| 场景 | 修前 | 修后 |
|---|---|---|
| 静止 R1 / L1 | OK / OK | OK / OK（起跳前多 0.2 s 停稳） |
| 走 1.2 → R1 | **FAIL**（落地翻滚→PASSIVE）| **OK**（3.24 刹停→3.46 起跳→5.24 FIXED_STAND）|
| 走 1.2 → L1 | **FAIL**（卡 SIDEFLIP/WAIT）| **OK**（3.46→5.64 FIXED_STAND）|
| 走 0.5 → R1 | OK | OK |
| 走 1.2 → 松杆 0.2 s → R1 | **FAIL** | **OK** |
| 走 1.2 → R1（杆不松）| **FAIL** | OK（翻完接回 FLATWALK 继续走）|
| R1→L1→R1（1.0/1.8/2.6）| **FAIL**（打断摔）| **OK**：3 个都执行，2.98→3.34→5.52→5.86→7.64 |
| R1 @1.0 再 R1 @1.5 | 只执行 1 次 | **OK**：2 次（3.34 起第二个）|
| R1/L1 连按 5 次（0.2 s 间隔）| 只最后一个执行 | **OK**：5 个依次执行（3 后空翻+2 侧空翻，12.28 结束）|
| 走→L1→走→L1→走→L1 | OK 但航向被带偏（y −10.3..−5.8）| **OK** 每次 x 基本不变、y 每次 +1.4 m（−8→−6.6→−5.1）|
| 空翻中按 O / □ | **FAIL**（打断摔）| **OK**：忽略，翻完自动 FIXED_STAND / 续走 |
| armed 后按 O | 起跳后被打断 | **OK**：取消，未起跳 |
| 空翻中按 PASSIVE | 立即倒 | 立即倒（按设计） |
| 翻完 0.5 s 后走 | OK | **OK**（2.98 交接，3.5 走）|
| 走→O | — | **OK**（先刹停 0.42 m 再 FIXED_STAND，up 1.0）|
| 走→O→走 / 走→O→R1 | — | OK / OK |
| 走 0.8→sit trick | OK | OK |

**新时序**：后空翻 起跳→FIXED_STAND ≈1.8 s（原来 1.54 s，多 0.24 s 等站定）；侧空翻 ≈2.2 s（不变）；队列连翻间隔 0.34–0.36 s；后空翻落地保持现为 kp120→200/kd6/轮 kd4；侧空翻不变（55→120→200/6，轮 kd2）。
文件：`test_flip_chain.py`、日志 `y23_eval/entry_v446_v447_v448/flip_{base,after5}.log`。

补充（同一提交）：
- `--script` headless 的状态切换也走 `request()`（含停稳/队列语义），并修掉 headless 循环里**多调一次 `sim.step()`**（此前 headless 仿真按 2× 速度跑，空翻/技巧在 `--script` 下必失败；交互循环本来就是单步，所以 GUI 日志里的时长是对的）。
- 队列上限 5（连按 5 次 L1/R1 全部执行：3 后空翻 + 2 侧空翻）；PASSIVE 状态按 L1/R1 不 arm（提示先起身）。
- headless 冒烟（走→R1→R1→L1→O）：`['FACTORY_STAND:0.5','FLATWALK:2','BACKFLIP:3','FACTORY_STAND:2','SIDEFLIP:3','FACTORY_STAND:3']` 无 `[guard]`，结束 up 1.0。
- 交互验证（P3 `./run.sh`，default v449）已重启生效；建议实测：走 1.2 → 直接按 R1/L1（会先刹停 0.3–0.5 s 再翻）、连按 R1/L1 若干次（排队依次做）、空翻中按 O/□（忽略）、按 PASSIVE（立即生效）。


### 2026-12-16（九）按 11:43 日志修“上楼梯失败”：对正/自动爬完 + 障碍物挪位 + 旧石阶加坡道

**先看日志（`motion-20261216-114300.csv` 6 个 session + `gui.log`）**：这一轮**空翻全部成功**（6 次后空翻 1.76 s + 2 次侧空翻 2.2 s，全部落稳 up=1.0），失败**不在空翻**：
| session | 现象 | 原因 |
|---|---|---|
| 0 | 爬到第 1 级后减速（cmd 1.0→0.14）→ 滑回地面 → 倒车 → 向后翻倒（(0.80,-3.03)） | 台阶上不能松油门/倒车（包内“楼梯中途停车/高速下楼未放行”）；上阶后需要 ≥1.0 m/s 持续前进 |
| 1 | L2 0.48 上楼梯，进入时 y=-2.59（偏左 0.4 m）且此前 wz −0.30 → 爬 1 m 后从 y=-2.4 侧边滑落 | 1.2 m 宽实验室楼梯 + 入口横偏/偏航 |
| 5 | 从 (0.75,-2.94) 静止起步 1.08 直行 → 上到 x=1.05 后向 +y 侧滑（-2.96→-2.25）→ 掉下 | 入口偏航（之前 0.8 转向后未对正），窄楼梯上斜着爬 |
| 2 | 在 (1.4,-1.3) 倒车撞到 **obs5 立柱** (1.2,-1.2) → 翻倒 | 地图 spawn→楼梯通道上有 5 个小障碍（obs2 横杆 (0.6,-1.6)、obs5 立柱 (1.2,-1.2) 等），撞/压会翻 |
| 5 尾 | 摔倒后 GETUP 跑了 6.9 s 仍未起（up −0.98），用户 reset | GETUP 有些姿态很慢（实测该姿态约 11 s 才起，见下），别急着 reset |

**复现**（`diag_stairs2.py`，修前）：入口偏航 +10°/+15° → 摔；−15° → 摔；+10° 且离台阶仅 0.2~0.3 m → 摔；爬楼梯中给任何 wz（连 ±0.06！）→ 全部摔；台阶上松杆/倒车（视位置）→ 滑落/翻倒；撞 obs2 横杆 → 翻（up 0.13）；从 +x 侧撞 obs5 立柱 → 翻。

**修法（FSM 层，默认开，`--no-stair-assist` 可关）**：
1. **上楼梯入口对正 + 居中**（`_stair_context` / `_stair_assist`）：在 4 条楼梯的“入口走廊”（lab：x∈[-1.8,0.70], |y+3|≤0.62；flight B/C：x∈[-12.2,-9.6], |y+2/6.2|≤0.68；旧石阶：y∈[-0.9,0.45], |x+4.2|≤0.58）内且玩家给前进（vx≥0.2、|wz|≤0.45、|vy|≤0.45、|偏航|≤0.55 rad）时：把朝向 P 控制到楼梯轴向（+x；旧石阶 +y）、横向 P 控制到中线（vy = clip(-1.8·e,±0.4)）；**偏航误差 >0.12 rad 时只以 ≤0.12 m/s 蠕行并原地对正**（覆盖只差 10–25 cm 起步的情况）。玩家明显要转向/横移（|wz|>0.45 或 |vy|>0.45）或朝反方向时不接管。
2. **上了台阶自动爬完**（`stair_locked`）：楼梯模式一触发（或进入台阶区）→ 强制 `vx ≥ 1.0`（玩家可更快到 1.2）、`wz=0`、小横向居中（vy≤±0.15），直到平台（lab x>2.35；B/C x>-8.02；旧石阶 y>4.55）。因此：**台阶上松杆/倒车/转向/横移都不会掉下去**，机器人会把这段楼梯走完；到平台后若已松杆就停在平台上（实测 x≈2.66, up 0.92+）。期间 O/□/△/特技请求被忽略（PASSIVE/ reset 仍生效），可照常按 R1/L1 排队空翻（先爬完到平台再翻）。
3. **地图调整**（`flat/as2w_scene.xml` 与 `flat/make_world.py` 同步改）：把 5 个小障碍从 spawn→楼梯通道挪到**障碍测试带 (9.0–10.2, −8.2…−7.2)**（obs1 (9.0,-7.2) / obs2 (9.6,-7.2) / obs3 (10.2,-7.2) / obs4 (9.0,-8.2) / obs5 (9.8,-8.2)）；**旧石阶 st3 后加下坡 `st_ramp`**（y 3.7→4.9 降 0.30 m），石阶现在能上也能下（之前 30 cm 落差直接走下去会翻）。

**验证**（`test_stair_assist.py`，修后）：
- 实验室楼梯入口偏航 **0/±5/±10/±15/±20°**：9/9 全部上顶，up_min 0.86–0.93 ✅（修前 +10/+15/−15 全摔）
- 近距起步 x0=0.35/0.55/0.65/0.75 × yaw 0/±10：12/12 全部上顶（x0=0.65,+10 时 up_min 0.75 但走完）✅
- 接近中临时 wz±0.3×0.4 s / vy+0.2×0.5 s：全部上顶 ✅
- **台阶上**（x≥1.10 后）松杆 / 倒车 −0.8 / 转 wz −0.8 / 横移 vy −0.4 / 降 L2 0.44 / 1.2 反向：全部**自动爬完并停到平台**（x≈2.64–2.67, z 0.97–0.98, up_min 0.92）✅（修前会滑落/翻倒）
- 慢速 0.44/0.3 起步：自动在台阶段提速到 1.0 → 上顶 ✅
- 楼梯 B/C：yaw 0/±10、v 1.0/0.44 全过（zmax 0.68/0.76 平台）✅
- 旧石阶：yaw 0/±10、v 1.0/0.6 全过并顺新坡道下到地面（ymax 4.4–4.95, up_min 0.97）✅
- 平地不受影响：y=-1.5/-2.1、x=-7,y=-4、原 obs2 位置直行、走廊内倒车/反向：全部平顺无触发；障碍带内仍可撞（(8.8,-7.2)→obs2：绕开继续走）✅
- 空翻回归 `test_flip_chain.py` 18 项：除故意 PASSIVE 项外全部 OK ✅
- GETUP：从楼梯摔落后的起立实测**约 11 s** 才完成（PASSIVE 1.2 s→GETUP→FACTORY_STAND），期间 up 一直 −1 属正常过程；不要 7 s 就 reset。
**已知/限制**：入口对正只在我们 4 条楼梯走廊内生效；在台阶上不再响应转向/倒车（这是有意的）；跨过 4 cm 沙/泥板边仍可能误触发 0.9 s 上台阶分支（v449 旧行为）；斜着从别的方向硬上/被侧向推进台阶仍可能摔；`--no-stair-assist` 可完全关闭本辅助做对照。

### 2026-12-16（十）AnyMotion 并入 FSM 本体窗口/世界 + 长程排队/循环调用

**需求**：AnyMotion 技能要在 FSM 里被长程反复调用；用户选择"把 AnyMotion 并入 FSM 本体窗口/世界"（不再独立窗口/外部进程，与 v449 等技能互相切换）。

**实现**
- `flat/make_any_scene.py` → `flat/as2w_scene_any.xml`：把官方 `assets/anymotion/scene.xml` 的 `robot/*` 机器人子树（18 网格、16 `<general>` 执行器、8 条 `<contact><exclude>`）并入 `flat/as2w_scene.xml`（我们的地图 + Y23 机器人），官方机器人初始停在 (40,0)（qpos0），**FSM 默认模型改为它**；`flat/as2w_scene.xml` 保持只读可回退。
- `tools/anymotion_core.py`：抽出共享合同/指标（`clip_metrics`/`pmsm_audit`/`load_meta`/`clip_rows`/`_pmsm_clip_ctrl`）+ `OfficialAnyMotion`（按名称定位 `robot/*` 关节/执行器；`place()` 重置到参考帧 0 并清零 warmstart；`begin_frame/pre_step/post_step/end_frame` 每 20 ms 帧 4×5 ms 子步；`enter_mode/leave_mode` 切选项与地面摩擦；`park()`）。`tools/anymotion_run.py` 改为复用该 core（独立场景复验仍可用）。
- `Sim`：识别 `robot/*` 为官方机器人 —— 碰撞掩码/`solref` 加硬/轮阻尼清零/执行器映射/torque 检测都只作用于我们的机器人；新增 `set_official_robot(active)`：非播放时关闭官方机器人碰撞并把它排除出解算器；播放时恢复其原始掩码**并把地形 `solref` 恢复官方 `(0.02,1)`**（`0.007` 是给本体技能用的，会改变官方机器人落地接触）；结束后恢复。
- `AnyMotionWorld`（`as2w_fsm.py`）：触发→排队/循环/重放；在 `FACTORY_STAND` 站定后启动；播放期间：`dt=0.005 implicitfast, iterations 10, ls 20, tolerance 1e-8`、地面摩擦 1.0、官方机器人瞬移到空地 (6,−8)（候选 6 个，避开我们的机器人 ≥2.2 m）、我们的机器人继续由 FSM 保持 FACTORY_STAND（kp200/kd4）；每帧 `fsm.step(0)` + 4 子步（本体力矩 + 官方 PMSM 裁剪）；相机跟随官方机器人；结束/队列空 → 恢复选项/摩擦/地形 solref、关闭官方机器人碰撞并停到 (40,0)、相机回本体机器人、FSM 留在 FACTORY_STAND。任意技能/移动输入打断并清队列+循环（`abort`），已按住的摇杆/方向键在回中前忽略（`suppress_move`）。
- 按键：键盘 `y`+编号 排队/播放、`y0`/`z` 循环开关；手柄 `R2` 组合不变（直选/上一下一/家族/重放/列表）+ `L2+R3` 循环、`L2+L3` 列表、`L3` 列表、`R3` 重放/排队；默认地图 `flat/as2w_scene_any.xml`。
- 无窗口脚本：`ANYMOTION:<1-104>:<重复次数>`（原第三段秒数改为重复次数，0→1），可串联多个 ANYMOTION；非 ANYMOTION 段仍用 `--cmd`。

**验证（P3，`venv mujoco`：mujoco 3.2.3 + ORT 1.23.2 + numpy）**
- 官方场景在 3.2.3 下（`scene_323.xml`）：104/104 tracked & strict；与 `official_skills.csv` 通过/失败 104/104 一致（与 3.11 结果一致）。
- 组合模型保真（原型，`/home/robot/any_combined_test.py`）：104/104 full+strict；与独立官方场景 104/104 一致；max 差 drot 0.002°、ori_end 0.0043°、xy_end 0.0003 m；本体机器人全程 upright_min 0.9922、z 0.437。
- **本体世界单会话 104 clip**：`runs=104, full=104, strict=104`；与独立场景 104/104 一致；指标最大差 drot 0.0017°、ori_end 0.0046°、xy_end 0.0003 m；本体机器人 upright 1.0、结束 z=0.4484、FACTORY_STAND；37 s（headless）。证据：`eval/anymotion/inworld_rerun.csv` + `inworld_rerun_20261216.log`。
- 模型等价（`tests/test_anymotion_world.py`）：平地走 max|dpos|≤1e-5（典型 1e-9–1e-8）、后空翻 ≤1e-14；状态逐帧一致。
- 队列/循环/清理：`test_anymotion_world.py`（A→B→A→B 循环、abort 清队列、选项/摩擦/接触/停放恢复、本体机器人 upright_min 1.0）。
- 切换：`--cmd 0.8,0,0 --script "FACTORY_STAND:0.5,FLATWALK:1.5,ANYMOTION:100:1,FLATWALK:1.5,ANYMOTION:2:1,FACTORY_STAND:1"` 全过（两次 AnyMotion strict；走↔AnyMotion 切换正常）。
- 回归：`test_mimic_combo`、`test_gamepad_unit`、`test_v398_unit`、`test_flip_chain`（旧地图 + `AS2W_TEST_SCENE=flat/as2w_scene_any.xml` 组合地图）、`test_stair_assist`（旧地图 + 组合地图，见下）、`test_anymotion_world` 全过。
- 说明：楼梯等接触密集场景在组合模型下轨迹与单机器人模型有 ~cm 级差异（混沌放大：初差 1e-8 量级），但爬顶状态/成功率一致（`AS2W_TEST_SCENE=... test_stair_assist` 通过）。

### 2026-12-16（十一）配置差异分析：AnyMotion 的官方 mjlab 配置 vs FSM 本体配置

按用户提问"fsm 本体的 mjlab 设置和 AnyMotion 有什么区别、采用什么配置才合理"补充分析（详见 `docs/anymotion-inworld-config-20261216.md`）：
- **机器人模型**：总质量同为 26 kg、腿质量/惯量逐项一致；本机 base 10.58 kg = 官方 base 10.08 + JT128 0.5 的合成（CoM 差 0.8 mm、主惯量差 ~1.5%）。真正的模型差异：本机 18 个 **STL 网格碰撞**（condim3、无 armature、自碰撞关闭），官方 31 个 **primitive 碰撞**（condim6、armature 0.026/0.038、自碰撞开+8 excludes）。
- **控制**：本机 `<motor>` 力矩 + 软件 PD（v449 kp55/kd2、轮 kd1；FS/GETUP kp200/kd4）；官方 `<general>` affine 位置 PD（kp 102.644/150.018、kd 6.5345/9.5504、轮 kd0.5）+ 每 5 ms PMSM 包络裁剪。站姿/初值也不同（STAND 0.45 vs default_q [0,0.9,−1.8,0] / 参考帧 0 z 0.349–0.56）。
- **环境**：本机 1.25 ms Euler/100/50 + 接触 solref 0.007（`Sim` 加硬）；官方 5 ms implicitfast/10/20 + 地形 0.02、机器人 0.01 → 接触 solref 0.015。摩擦按 max 规则两者有效都是 1.0（原始地面 0.62 不生效；仅沙地 1.1 有差）。
- **实验结论**：AnyMotion 在 FSM 配置下仍 104/104 strict，但偏差 drot≤16.4°、xy≤11.8 cm、z≤4.2 cm（官方配置 ≤0.007°/3.6 mm）→ 裕度缩到 1/2–1/3、不再可对照官方指标；本机技能在 mjlab 环境下空翻落点差 0.57 m、侧空翻相位变化、楼梯横向漂 0.53 m → 已验收行为改变。**采用双合同隔离**（当前实现）：共享世界/窗口/进程，AnyMotion 用官方模型+官方环境，本机技能用 FSM 已验收模型+环境；不做全局统一（统一到官方机器人+环境 = 新版本，需重验/重训 v449/起身/空翻/楼梯）。
- 证据：`eval/anymotion/config_experiments_20261216/`（A–D 四组 104 clip CSV、`summary.json`、两个可复跑脚本）。

### 2026-12-16（十二）官方 mjlab 配置与资产打包 + 全局统一迁移方案

**用户决定**：全局统一成官方 mjlab 配置；**在做之前，先将官方 mjlab 配置与资产打包并总结文档**。

**打包（本次完成）**
- `tools/pack_official_mjlab.py`（新增）：解析官方 `assets/anymotion/scene.xml` / `policy_spec.json` / `clips.json`，生成：
  - `official_mjlab/robot_as2w_official.xml`：官方 `robot/*` 机器人独立 MJCF（26 kg；31 primitive 碰撞 condim6 + 8 excludes；armature 0.026/0.038；官方 16 执行器；官方选项 `dt 0.005 implicitfast 10/20`；keyframe；无地形；`meshdir=../flat/meshes`；为 3.2.3 去掉 `ccd_iterations`/light `type`）。P3 验证：nq 23/nv 22/nu 16/nbody 19/ngeom 67/nmesh 18/njnt 17、excludes 8、质量 26.0，与 `scene_323.xml` 机器人参数逐项一致。
  - `official_mjlab/official_mjlab.json`（74 KB）：机器人（bodies/joints/armature/碰撞体/excludes/默认姿态）、环境与等效接触（`dim 6, µ 1.0, solref 0.015, condim 6`）、执行器/增益/PMSM、观测/动作/终止/strict 合同、策略与 104 参考哈希、世界/空地、双合同基线、`unification_target`（范围/要求/状态 PRE-MIGRATION）。
  - `official_mjlab/provenance.json`（AnyMotion v0.1.0 `5c5a24dd…`、policy SHA `6dd593ac…`、best.pt SHA `54b1a48d…`、验证记录、P3 环境、SIM_ONLY 声明）、`official_mjlab/SHA256SUMS`（139 条，全部校验通过）。
  - 归档 `dist/as2w-official-mjlab-20261216.tar.gz`：**42.3 MB / 166 文件**（自包含：README + config/JSON/robot XML/provenance + 官方 policy/104 refs/scene/spec + 世界地图/组合模型/meshes/src + tools + eval 证据/配置实验 + docs；确定性 gzip mtime=0）；SHA-256 `24dcb052bd795ff11d1f35c790b206d9aa2b4eb7e5120d25d2e63d91c1ca8053`；解压后 `sha256sum -c SHA256SUMS` 165 条全过。
- `official_mjlab/README.md`：总结文档（配置快照、资产清单/哈希、验证快照、使用命令、来源/边界/许可声明、双合同基线 vs 统一目标、迁移摘要）。
- `docs/global-unify-mjlab-plan-20261216.md`：全局统一迁移方案（范围/非目标、统一前后对照、`Sim`/FSM/技能/测试/策略影响面、S0–S5 阶段与门/回退、验收门、AGENTS §1.2 训练合同与版本合规、风险与缓解、D1–D6 前置决策、回退方案、证据索引）。

**配置事实（官方 mjlab as2w）**：26 kg；16 个 affine 执行器：腿 hip/thigh kp 102.644 kd 6.53451、calf kp 150.018 kd 9.55044（±60/90），轮速度伺服 kd 0.5（±15）；每 5 ms PMSM 裁剪（knee 0.70、w_max 25/25/16.67/98.47）；选项 dt 0.005/implicitfast/iters 10/ls 20/tol 1e-8；地形 1.0 摩擦；机器人-地面接触 `dim 6、µ 1.0、solref 0.015`；`obs_hist[10,60]+goal[470]→action[16]`；strict `|drot|<30°、ori_end<30°、z_max<0.0874 m、xy_end<0.35 m、tracked_to_end`；hold 1.0 s。

**状态**：打包/文档/方案完成；**迁移未开始**（按"做之前先打包总结"）。当前默认仍为双合同基线 `fe16cae`，P3 GUI 运行中；开始迁移前需确认 D1–D6（见迁移方案 §7）。

### 2026-12-16（十四）统一迁移停止/回退；FSM 回原配置 + 官方 AnyMotion 独立长程脚本

**用户决定**：全局统一迁移在验收门失败后，改为"按原本 FSM 本体配置做 FSM 脚本，官方 AnyMotion 单独做一个脚本"；AnyMotion 延续上一轮要求：**不要播完回原位置，而是支持长程**。

**统一迁移尝试（归档分支 `unify-official-mjlab` = `4126963`，保留证据）**
- 统一模型 `flat/as2w_scene_official.xml`（世界 + 仅官方 `robot/*` + 官方选项/接触/affine PD/PMSM）；`Sim` 官方固定增益 + 5 ms 子步 PMSM；`AnyMotionWorld` 单机器人/省环境切换；Backflip `REF_SCALE=1.2`、SideFlip 完整 120 帧 tape、`FLIP_REST_UP=0.995`、Spin 4×5 ms 内环。
- 通过：AnyMotion 104/104（runner + in-world 单会话 51 s）、flip chain 17 OK+1 故意 PASSIVE、SPIN、FS/GETUP、TRICKS、STUNT 1/3/7/9/10、平地低中速/碎石/圆锥/障碍带。
- 阻塞：**v449 楼梯/入口/旧石阶/慢速爬楼**（`test_stair_assist` 7 OK/46 FAIL、`verify_v441` lab 4/4 + lab yaw 8/8 失败、`test_entry_v449` 11 FALL）与 **STUNT 2/4/5/6/8/11**；诊断（`diag_stairs_unified.py`）旧增益/轮 kd/无自碰撞/无 armature/solref 0.007/无 PMSM/无辅助/变速全失败 → primitive 碰撞机器人 + 训练合同失配 → 需重训（AGENTS §1.2 新 policy_id）。
- 证据：`eval/migration_20261216/`；状态：`docs/global-unify-migrate-status-20261216.md`；方案：`docs/global-unify-mjlab-plan-20261216.md`（未采用）。

**最终方案（`main`/P3 当前）**
- **FSM 回原本体配置**：`as2w_fsm.py` = `b2f048c` 原版（世界地图 + Y23 机器人 + 原环境/增益；去除 AnyMotion 集成）；`flat/as2w_scene.xml` 默认；`run.sh`。修复 `tests/test_mimic_combo.py`/`test_anymotion_world.py` 随 in-world 移除。
- **AnyMotion 独立脚本**：`anymotion.py` + `run_anymotion.sh` + `gamepad.py`（从原 FSM 提取手柄类）；官方场景/机器人/环境；104 动作；**长程**：播完不回起点/不 park，anchor=当前 root xy，位置逐 clip 累积（`--start` 为初始锚点）；`--all/--clips/--loop/--cycles/--duration`；窗口按键+手柄 R2 组合键；`--headless` CSV/官方对照；`--list`。
- 验证（P3，`eval/fsm_anymotion_split_20261216/`）：
  - FSM：`verify_v441` 与基线逐行一致（平走 1.2=+1.094、lab 楼梯 1.2 到 x=10.83、flightB、碎石/圆锥/石阶 OK）；`test_flip_chain` 17 OK+1 故意 PASSIVE；`test_stair_assist` **53 OK/0 FAIL**；`test_gamepad_unit`/`test_v398_unit` 通过；smoke 正常（原状态文案 kp200/kd4、v449 kp55/2）。
  - AnyMotion：`tests/test_anymotion_long.py` 全过——4 clip×2 轮 8/8 strict + `anchor[i]=end[i-1]`；`#59 H2Q`×5 漂移 +0.96 m（无复位）；**104 全序列 strict 104/104、与官方表 104/104 一致、锚点承接、路径 50.2 m**；窗口 smoke（DualSense ok；#100 (0,0)→(+0.03,0)、#2 (+0.03,0)→(−0.05,0)）；`--all --loop --duration 5 --headless` 到点停、留原地。
- P3：`/home/robot/as2w_fsm` 更新为 FSM 原配置 + 独立 AnyMotion 脚本；GUI 重启为 FSM 原配置；AnyMotion 独立脚本可另开窗口（`./run_anymotion.sh`）。归档分支 `unify-official-mjlab`、tag `baseline-dual-contract`（`f38ea78`）保留。

### 2026-12-18（十五）场景加入宽踏面楼梯 + 长楼梯；P3 楼梯专家先不替换（存档）；官方 AnyMotion 上 GitHub

**用户决定**：① 楼梯专家先不替换；② 官方 AnyMotion 上传到我的 as2w_fsm GitHub；③ 当前 FSM 场景加入宽踏面楼梯 + 长楼梯。

**场景（新楼梯）**
- `flat/make_world.py` 增加 `wide_stair`（y=-10.2，宽 2.0 m；5 级×0.16 m，踏面 0.70 m，x 2.5..6.0；平台 6.0..6.8；下坡 6.8..9.8；顶 0.80 m）与 `long_stair`（y=-5.2，宽 1.6 m；9 级×0.15 m，踏面 0.30 m，x -4.2..-1.5；平台 -1.5..-0.7；下坡 -0.7..3.3；顶 1.35 m）；新增材质 `widestairmat`/`longstairmat` 与相机 `overview_wide_stair`/`overview_long_stair`；重新生成 `flat/as2w_scene.xml`（geoms 249→267，旧 geom 未改）。
- 位置先放在 y=-9.3，实测干扰 (6,-8) 翻转空地（`R1@1.0 then W walk@1.6` 变 FAIL）→ 南移到 y=-10.2 后 flip 链恢复 17 OK+1 故意 PASSIVE。
- 精确 AABB 新/旧 geom 无重叠（`tests/probe_new_stairs.py`）；新楼梯**未登记** v449 自动楼梯辅助 / 无 P3 集成 → 现有 lab/flightB/C/石阶自动爬楼不变。
- 验证（P3，`eval/world_wide_long_stairs_20261218/`）：`test_stair_assist` 53 OK/0 FAIL；`test_flip_chain` 17 OK+1 故意 PASSIVE；`verify_v441` 与基线一致；`test_gamepad_unit` 通过；AnyMotion smoke strict 2/2；P3 GUI 重启到新场景（0 error）。P3 专家独立探针（未接入）：宽踏面 3/3 到顶（9.9–12.1 s，up_min 0.93–0.94）、长楼梯 x0=-4.7/-4.4 2/2 到顶（4.8–6.2 s，up_min 0.84–0.89）、x0=-5.2 会漂出 1.6 m 梯段。

**P3 楼梯专家（先不替换）**
- 2026-12-17 把交付包（主推 U11a m40 / 备选 U10a m120，486 obs/16 act）接进 FSM 做了实验：台阶 B/C 自动接管 14/14 场景通过（x0 -10.35/-11.2/-12.2、yaw ±10°、慢速 0.44、顶停→FACTORY_STAND 站稳；备选 U10a 也可）；实验室楼梯（宽 1.2 m，训练包络 1.6–4.0 m 外）规范起点掉 4/8（加横向/航向偏置无效）、旧石阶（30 cm/0.6 m）OOD；`--no-p3-stair` 回退 v449 亦可。按用户"先不替换"→ **FSM 集成回退**（`as2w_fsm.py`/测试恢复原样，`p3_stair.py`/`test_p3_stair.py` 移除）。
- 交付包存档：`policies/p3_stair_u11a_m40/`、`policies/p3_stair_u10a_m120/`、`docs/p3-stair-handoff-20261217/`（含 `00-ARCHIVE-NOTE.md`）、`tools/p3_stair_ref_policy.py`、`tools/p3_stair_policy.py`（独立 ONNX/obs/Option A 模块，未接入）、`tests/probe_new_stairs.py`。以后接回：按 `00-ARCHIVE-NOTE.md` 的合同与自动接管边界（宽≥1.6 m 楼梯；lab 1.2 m/石阶继续 v449）。

**官方 AnyMotion 上传 GitHub**
- `main` 已含 2026-12-16 晚拆分后的 `anymotion.py`/`run_anymotion.sh`/`gamepad.py` + `assets/anymotion/`（官方 104 动作：policy.onnx、reference 104、scene.xml/scene_323.xml、policy_spec.json、clips.json 等）+ `tools/anymotion_core.py`/`anyMotion_run.py`（批量复验）+ 文档/证据；连同本次场景更新一起推送到 `https://github.com/YuTaoV5/as2w-fsm`（`main`；tag：`baseline-dual-contract`、`fsm-original-anymotion-20261216`、`scene-wide-long-stairs-20261218`）。

### 2026-12-21（十六）v453 F160 上楼策略在 FSM MuJoCo 测试并接入（lab / 宽踏面 / 长楼梯；flightB/flightC/石阶留 v449）

**用户**："请你在当前 fsm 的 mujoco 里面测试这个上楼梯权重，如果效果可以，并入 fsm"。

**测试（先测再并）**
- 交付包 v453 F160（`v453_rlfix_l28_broad_s601` m160；342 obs / 16 act；ONNX SHA `c7bb0577…`；`SIM_ONLY`、`hardware_enabled=false`）拷入 `policies/f160_v453/`（含 golden 120 帧/contract/export/README/SIM2REAL/train_config/train.sh/clip/PROVENANCE；PT 留在交付包，仅追溯）。
- 接口：`f160_stair.py` 按合同实现 6×57 obs（最新在前；上拍动作=摆腿限制后）/ONNX（腿 EMA 0.6、轮 cap ±0.7558 已烘图）/摆腿限制（轮-世界法向力和 <5 N → thigh≤1.20、calf≥−2.65）/目标（腿 default+0.25a、轮 10a）；golden 120 帧对拍 **最大误差全 0.0**。
- **在当前 FSM MuJoCo 世界**（`flat/as2w_scene.xml` Y23 网格机器人、1.25 ms Euler、软件 PD kp55/kd2 腿、kp0/kd2 轮；未改模型/增益；仅轮 ctrlrange ±12）直驱探针（30 拍零指令 + vx=0.32 + 航向保持；到顶=四轮平台 0.30 s）：**lab 6/6、wide 3/3（yaw±10/20 4/4）、long 3/3（yaw±10 2/2；yaw±20 0/2）到顶**；**flightB 正对 5/5 但 yaw±10 0/2**、**flightC 0/2**（24 cm 踢面 > 训练最大 20 cm）；速度不跟踪复现：cmd 0.32 → 实际 median lab 0.53–0.66、wide 0.45–0.51、long 0.69–0.79 m/s，轮饱和 0.78–0.93；`jam_brake` 未实现（训练有、交付评测无）。
- 结论：**lab / 宽踏面 / 长楼梯可用 → 接入**；**flightB 不稳（平台边漂移、交接姿态敏感）→ 留 v449**（v449 4/4 通过）；flightC、旧石阶、平地保持 v449。

**接入**
- `as2w_fsm.py`：新增 `F160STAIR` 状态（`f160_stair.py`）；`F160_KINDS=("lab","wide","long")`；`_stair_info()` 新增 wide/long 走廊；`_stair_assist` wide/long 只做 approach 对正/居中/限速（v449 不自动爬它们）；自动交接：`FLATWALK` approach 窗口内对正/居中/前推 → `stand_arm` 刹车到 `FACTORY_STAND` → 仍满足条件 → `F160STAIR`（30 拍零指令 settle → vx=0.32 + `wz=clip(1.0*(axis−yaw),±0.6)`）→ 四轮在顶平台 0.30 s → `FACTORY_STAND`（blend=0）→ `zero_latch` 等摇杆松开；爬楼期间忽略方向/转身/后退/其它状态（只收 PASSIVE）；upright<0.53/fallen → PASSIVE；`v`/`R3` 手动（梯区带 kind，否则 manual 直行）；`--no-f160` / `--no-f160-auto` / `--no-stair-assist`（同时禁 F160 自动）；帮助/状态/`[f160]` 日志。
- 交接细节：先在 y=-9.3 放 wide 干扰翻转空地→此前已南移 y=-10.2（保留）；此处新增：approach 限速 0.45 只在 F160 窗口内（更近起步 0.65–0.75 m 留 v449 全速，避免 0.75 m yaw−10 被 0.45 卡住）；F160 直接从 v449 走姿切会晃，改为刹车到 FS 站立再起（flightC/临近起步不受影响）。

**验证（P3，`eval/f160_stair_20261221/`）**
- `tests/test_f160_stair.py` **22 OK / 0 FAIL**（golden 0 误差；F160 自动 lab 4/4（end FS 2.26–2.29, z 1.05, xmax 2.29–2.31, up_min 0.88–0.90）、wide 2/2（5.67–5.69, z 1.25）、long 2/2（−1.42, z 1.80）；legacy lab 0.75 yaw−10（v449, xmax 7.30）、flightB 4/4（v449, xmax −3.23…−1.64）、flightC 2/2、stones 1/1、`--no-f160` lab/flightB 2/2、flat 不劫持；manual `v`（lab 停顶 FS；平地 manual→FS 稳 up_min 1.00）；zero_latch 保持 FS→松开→FLATWALK 不重触发）。
- `tests/test_stair_assist.py`：F160 默认 **53 OK/0 FAIL**；`AS2W_F160=0` **53 OK/0 FAIL**（v449 基线）。
- `verify_v441`：lab 0.4/0.8/1.0/1.2 均 end=(2.29,−2.94,1.05) `FACTORY_STAND` zmax 1.06；flat/flightB/flightC/碎石/石阶与基线一致；`test_flip_chain` 17 OK+1 故意 PASSIVE；`test_gamepad_unit`/`test_v398_unit` 通过；v449 专项（`test_stairs_lane` 28 CLIMBED/2 FAIL 已知斜向+转向案例、`test_entry_v447/448/449`、`verify_v398`/`verify_y22`）隔离 F160 保持原义；AnyMotion smoke strict 2/2。
- P3 `/home/robot/as2w_fsm` 同步 + GUI 重启（`flat/as2w_scene.xml`、0 error、帮助含 `v=F160上楼`、`[f160]` 状态）；README/eval/README/文档更新；commit/push GitHub `main` + tag `f160-stair-20261221`。
- **未做/风险**：`jam_brake` 未复现；速度不跟踪（命令≠限速）；只上行；无原 13 门/双引擎/实机/ARM64；**SIM_ONLY 禁止直接上机**；P3 专家包仍存档未接入。

### 2026-12-21（十七）严格去场景自动逻辑；F160 作为第二个「合一模型」按键切换（`2`=v449 / `v`=F160）

**用户**："严格不允许代码出现 approach 对正/居中 自动识别场景等等非本体可观测的东西放入状态机 … 看下上游仓库，将F160并入到合一模型中作为新的合一模型，然后当前直接做按键切换合一模型"。

**上游查看**：`origin/codex/cpro-remote-deploy`（`968a402`，CPRO 1216v3 五合一遥控状态机）：「策略5 楼梯/斜坡合一 (v449 L28+D6)」= 一个模型承担一类行走的合一模型；遥控/按键选择策略（L1 持续按住=策略5，内部还有专家选择）。本次未改 CPRO/真机；仿真侧按同样「合一模型 + 按键选择」原则落地，并严格去掉场景自动逻辑。

**删除（as2w_fsm.py）**：`_stair_info`/`_stair_context`/`_stair_assist`（approach 对正/居中/限速/stair_locked）、`_f160_stair_trigger`（自动 arm→刹车→FS→F160）、`F160STAIR`、`F160_KINDS/ENTRY/FIRST/TOP/TOL`、`zero_latch`、`f160_arm`、`--no-stair-assist`、`--no-f160-auto`；`FLATWALK↔F160WALK` 切换不再 `_reset_legs_to_stand()`。静态审计（tokenize）禁止标识符全无、`FSM`/`F160Walk` 无 `base_pos/xpos/geom_xpos/geom_pos/qpos[:3]`。旧 approach/自动测试与探针归档删除到 `_workbench-temp/obsolete-tests-20261221/`（`test_stair_assist.py`、`test_stairs_lane.py`、`test_entry_v447/448/449.py`、旧 `test_f160_stair.py`、`probe_f160_*`、`diag_stair*`、`extra449.py`、`replay_log449.py`）；旧 `eval/f160_stair_20261221/`、`docs/f160-stair-20261221.md` 标为历史取代。

**新（合一模型按键切换）**：`2`/`□`=**v449 合一模型**（FLATWALK 原样）；`v`/`R3`=**F160 合一模型**（`F160WALK`/`F160Walk`，342/16，30 拍 settle，kp55/kd2，只取 stick vx≥0→F160 vx 0..0.45，vy/wz 不送，机身 yaw 航向保持 `wz=clip(1.0*(entry_yaw−yaw),±0.6)`，`--no-f160-heading-hold` 可关；`--no-f160` 关 F160 模型）。直接切换、无自动模型逻辑；8 站定、0 被动。

**实测（P3，`eval/unified_models_20261221/`）**
- `tests/test_unified_models.py` **21 OK / 0 FAIL**（golden 120 帧误差 0；静态审计 OK；F160 键 v+W→8：lab 3/3（yaw0/±10，end FS 2.31–2.52 z 1.03–1.05，up_min 0.88–0.90）、wide 2/2（z1.25）、long 2/2（z1.80）、flightB 1/1（−7.90,−1.58,0.69）；F160→v449 零杆 moved 0.07 m；v449(W)→F160 行走中 up_min 1.00；F160 平地：W 3s dx+1.47、零杆 3s 仍 +1.28（~0.47 m/s 不停）、反向钳 0、wz 无效（dyaw −2°）、vy 无效；v449 原始：lab x0−0.3 xmax7.61、wide9.20、long3.44、flightB−0.72；`--no-f160` v 忽略）。
- 详见 `eval/unified_models_20261221/`：`probe_f160_manual.log`（平/梯/速度/偏置；lab ±20 掉、wide/long ±10 可、flightB yaw0 可 yaw±10 掉）、`probe_handover.log`（v449 原始 lab x0=0.55/−1.0 vx1.2 摔；zero stop；F160→FS 顶 blend 0/1/3 全稳；F160→v449、v449→F160）、`diag_f160_flightC.log`（flightC 起点敏感：直接 5/7 上、FSM 键控 2/4 掉/未到顶 → 不作支持项）、`fsm_verify_v441_raw.log`（无辅助 lab 原始 0.4 卡 0.76/0.8 到 1.24 z0.59/1.0 摔 GETUP/1.2 到 10.96；flat 不变）、`fsm_verify_y22.log`（30 PASS/0 fail）、`fsm_flip_chain.log`（17 OK+1 故意 PASSIVE）。
- P3 重新同步 + GUI 重启（`2=合一模型v449 v=合一模型F160`、`[f160] ... enabled=True`、0 error）；GitHub `main` + tag `unified-models-20261221`。
- **风险/未做**：SIM_ONLY 未上真机/CPRO；`jam_brake` 未实现；速度不跟踪；F160 只前向/上楼（零杆前移、不能倒车/转向/横移，非 v449 替代）；无自动对正/停顶（用户负责对准与停顶时机）；flightC 不保证；F160→FS 斜坡中部未验证；P3 专家包仍存档未接入。

### 2026-12-21（十八）F160 在 FSM 里"效果不好"的根因：load 计数漏静态楼梯体 + 物理合同档 + 满 W 0.60（trot 恢复；flightC 可上）

**用户**："我发现纯 f160 的上楼梯能力很强，trot 也有步态，为什么在 fsm 仿真里面效果不好"。

**诊断（P3，`eval/unified_models_20261221/`）**：
- 根因①（我们接入 bug）：`F160Walk._wheel_loads` 只统计"轮 vs body 0"；FSM 世界的 lab/flightB/flightC/wide/long 台阶/平台在**静态子体**（不在 body 0）→ 台阶上轮载≈0 → 摆腿软限位对四腿常开 → 对角 trot 退化。修复：统计轮 vs 所有非机器人地形体（world+静态体；排除 base/legs/wheels 自身）。修复前 lab `both=.72 A=.01 B=.20` → 修复后 `both=.39 A=.10 B=.39`（native `both=.24 A=.22 B=.20`）。
- 根因②（plant 不同）：native F160 = 5 ms implicitfast/elliptic/impratio10、27.512 kg、armature .01、frictionloss .5/.15、圆柱+STL 轮、base/legs μ.35/solref .02；FSM 默认 = 1.25 ms Euler/pyramidal/impratio1、26.000 kg、armature 0/.02、无 frictionloss、仅 STL 轮、全 μ1.0/solref .007。2×2：native plant 上 FSM 几何 lab/wide/long/flightC 均 TOP（flightB vx.45 TOP / .32 掉）；FSM plant 上 native G0/G1/G2/G3 TOP。消融：**仅切 5ms/implicitfast/elliptic/impratio10** → flightC 起 `both .68→.29、A/B .09/.17→.21/.15`、end −8.44→−7.88 上到平台；其余 inertia/geom/mass/masks 影响小。
- 根因③：几何 OOD（lab 1.2 m 宽/不等高/0.7 m 平台；flightB/C gap+0.8 m 平台；flightC 24 cm > 训练 20 cm）+ 手动无自动对正/停顶 + 原来满 W 只给 0.45。
- 修复：`_wheel_loads`；`FSM.F160_PLANT={0.005, implicitfast(3), elliptic(1), impratio 10}`，进入 F160WALK `_set_plant`，离开恢复 `{0.00125,0,0,1}`；`--f160-plant {native,fsm}` 默认 native；`F160Walk.FWD_VX=0.60`；未改质量/碰撞/摩擦/增益/机器人（仅 model.opt）；无场景/自动逻辑不变，静态审计仍过。
- 结果：`tests/test_unified_models.py` **24 OK / 0 FAIL**（含 plant 进入/恢复断言）。F160 键 v+W(0.60)→8：lab 0/±10（4.5 s）3/3 FS（2.32–2.37, z 1.04, up_min .87–.90）；wide 0/+10（8.9 s）2/2（5.76–5.77, z1.25）；long 0/+10（6.4/6.3 s）2/2（−1.30/−1.32, z1.80）；flightB（7.2 s）→−8.12,−1.80,0.67 up_min .94；**flightC 2/2**（−10.5 d6.6 →−7.87,−6.01,.76 up_min .93；−10.35 d6.2 →−8.25,−6.00,.70 up_min .92；扫时 4 起点×5.8–7.0 s 全 FS 落平台）。F160 平地：W3s dx+1.54、零杆+1.30（不停）、反向+0.76 up_min .69 不倒、wz/vy 无效。F160→v449 moved .07；v449(W)→F160 up_min 1.00。v449 原始不变（lab −0.3 xmax 7.61 等）；flip 17 OK+1；y22 30 PASS；AnyMotion strict 2/2。
- 仍弱/未做：long yaw−10°；lab ±20°、flightB yaw±10°；flightC 24 cm OOD 按 8 ~5.8–7.0 s 时机敏感；`jam_brake` 未实现；速度不跟踪；仅切 model.opt 非 native 全同构（26.0 vs 27.512 kg、轮仅 STL、armature/frictionloss/μ/solref 未改）；SIM_ONLY 未上真机/CPRO。
- 文档：**`docs/f160-fsm-gap-analysis-20261221.md`**（新，现行根因+证据+修复）；`docs/unified-models-key-switch-20261221.md`、`policies/f160_v453/PROVENANCE.md`、`eval/README.md`、`eval/unified_models_20261221/*`（诊断/消融/扫时日志）更新；P3 同步 + GUI 重启；GitHub `main` + tag `f160-trot-fix-20261221`。

### 2026-12-21（十九）新建独立 FSM `unified_fsm/`：直接使用 F160 原生仿真环境资产（不改老 FSM）

**用户**："既然你是做新的合一模型，直接按照 F160 的仿真环境资产重新做个新的 fsm 独立于老 fsm"。

- 新建 **`unified_fsm/`**（独立于老 `as2w_fsm.py`/老 Y23 机器人/老世界/老 `f160_stair.py`；老 FSM 未改，legacy）：
  `unified_fsm.py`（READY/F160WALK/FACTORY_STAND/PASSIVE + 键鼠/viewer/headless/script）、`run.sh`、`env/`（F160 `robot.xml`、18 STL meshes、`harness_mj.py` 原样、`world.py`/`world_f160.xml`）、`models/f160_v453/`（policy SHA `c7bb0577…ce22fb`、contract/export/golden/SHA）、`tests/test_unified_fsm.py`（+仅测试用 `reference_f160_stair.py`）、`eval/`。
- 环境 = F160 交付合同：27.512 kg、5 ms implicitfast/elliptic/impratio10、原生 affine PD（腿 kp55/kd2、轮 kd2 ±15 ctrl ±12）、armature .01/frictionloss .5/.15、圆柱+STL 轮、base/legs μ.35/solref .02、脚 μ1.0/.007；世界地板/台阶 μ1.0/solref .007、**地形全部 world body 0**（轮-世界 loads 正确）；8 lanes：native4(默认)/native10/lab/long/flightB/flightC/wide/flat（`env/world.py` 生成）。
- 无场景自动逻辑：lane 键/R = 用户显式重置到起点（READY，冻结 F160 reset 姿态，等待不扰动起步）；F160 起步姿态敏感：动态 STAND 等待后直接再走部分硬梯会掉 → 从 STAND 再走需先 R/lane 回 READY；`space` 松杆不停车；`8` 站定、`0` 被动；upright<0.53→PASSIVE（无 GETUP，R/lane 重置）。静态审计：`step()` 不读世界坐标/lane 表；无旧 import；`root_xyz` 只在 telemetry/viewer。
- 修复复跑顺序依赖：`reset_lane` 清零 MjData ctrl/qacc/qacc_warmstart/qfrc_applied/time + mj_forward → 复用 FSM 连跑 flightB/C 与全新一致。
- 测试（P3）：`unified_fsm/tests/test_unified_fsm.py` **36 OK / 0 FAIL**（env/合同审计；parity vs golden 参考 80 拍最大差 0；READY 冻结; STAND 保持; F160 v+W(0.45)→8 全部 lanes：native4/10, lab 0/±10, wide 0/+10, long, flightB, flightC 均 FS 站定 up_end .96–1.00；flat 前向 +1.25/零杆 +1.13/反向 +0.88/转向横移无效/space 后 +0.49；键；tilt guard；静态审计；CLI smoke）。按 8 时机：native4 4.3–4.7, native10 6.1–6.5, lab 0 4.2–4.6 (+10 4.1–4.4, −10 4.2–4.6), wide 8.7–9.1, long 6.0–6.5, flightB 4.3–4.7, flightC 4.4–4.7 s（含 0.6 s settle；无自动停顶）。
- 部署 P3 `/home/robot/unified_fsm` + 新 FSM GUI 重启（停老 GUI；日志 `unified_fsm/eval/p3_gui_unified.log`）；GitHub `main` + tag `unified-fsm-f160-native-20261221`。
- 限制：仅 F160 一个模型（v449 留老 FSM）；无 gamepad/日志 CSV/空翻/特技/AnyMotion/沙泥圆锥/老石阶；F160 不能倒车转向横移零杆停车、无 GETUP、`jam_brake` 未实现、速度不跟踪、按 8 时机敏感；**SIM_ONLY 未上真机/CPRO**。详见 `unified_fsm/README.md`、`docs/unified-fsm-f160-native-20261221.md`。

### 2026-12-21（二十）新独立 FSM `unified_fsm/` v2：地形换回老 FSM 原样 + v449/F160 双合一模型按键切换

**用户**："F160 的合一模型不应该合入到平地斜坡+下楼梯和之前 v449 一样吗？地形和之前 fsm 保持一致"。

- `unified_fsm/` v2：
  * **地形 = 老 FSM 世界原样**：`env/legacy/as2w_scene.xml`（拷贝老 `flat/as2w_scene.xml`）；`env/world.py` 合并 F160 robot + 老地形 → `env/world_f160.xml`（lab_stairs/stair_flights/wide_stair/long_stair/cones/gravel/bounds/沙泥水/旧石阶/斜坡等；地面 μ.62、沙 1.1、泥 .42、台阶 μ1.0/solref .007 原样；相机/材质保留）。机器人/物理仍是 F160 交付资产（27.512 kg、5 ms implicitfast/elliptic/impratio10、原生 PD、armature .01、frictionloss .5/.15、圆柱+STL 轮、base/legs μ.35/.02、foot μ1.0/.007）。
  * **双合一模型按键切换**：`2`/□ = **v449 合一模型 FLATWALK**（`models/v449/v449.onnx` SHA `1bda23a2…`；342+mem4；raw graph；腿 55/2、轮 kd1；平地/转向/倒车/横移/零杆保持/沙/泥/旧石阶/lab+wide+long 上梯下坡/flightC(≤1.1)/flightB(0.6–0.8)）；`v`/R3 = **F160 合一模型 F160WALK**（v453 F160；342/16；轮 kd2；settle 30；满 W→vx.45；机身 yaw 航向保持；lab 0/±10°、wide 0/+10°、long、flightB（起点 −10.20）、flightC 上梯+8 站定；平地前向/零杆前移；不能倒车/转向/横移/旧石阶）。走行中 `2`↔`v` 直接切（不瞬移）；READY 下 `2`/`v`/W 开始；`8`/O 站定（动态 DEFAULT_POS kp200/kd4）；STAND 下 2/v 不启动（需 R/lane 回 READY）；`0` 被动；`upright<0.53` 自动 PASSIVE；`R`/lane 重置（`1`=spawn `3`=flat `4`=lab `5`=wide `6`=long `7`=flightB `9`=flightC `g`=stones(+90°)）；无 GETUP。
  * 地形在静态子体 → `sim.contact_scan()` 覆写为轮 vs 所有非机器人地形（修正老 FSM 漏静态楼梯体 → F160 摆腿限位/Trot 问题）。
  * 确定性：`reset_lane` 清 ctrl/qacc/qfrc/xfrc/time + mj_forward 后清零 qacc_warmstart → fresh/复用一致（修复 flightB/flightC 复跑顺序依赖）。
  * 无场景自动逻辑：lane 键/R 是用户显式重置（READY 冻结 F160 reset 姿态，等待安全）；`step()` 不读世界坐标/lane 表/TOPS；`root_xyz` 只 telemetry/viewer；TOPS 只 `lane_top`/`--list-lanes`（AST 审计）。
- 测试（P3）：`unified_fsm/tests/test_unified_fsm.py` **51 OK / 0 FAIL**：env/合同审计（27.512kg/5ms/implicitfast/elliptic/impratio10/armature/frictionloss/圆柱+mesh/老地形 7 bodies/μ/solref/PD v449 轮 kd1、F160 轮 kd2/轮载 ~277N）；F160 parity vs golden 参考 80 拍最大差 0；READY 冻结/STAND 保持；F160 老地形 lab 0/±10°(4.7/5.7/4.8s)、wide(9.0)、wide+10、long(6.1)、flightB(起点−10.20, 5.9)、flightC(8.2) → FS 站定 up_end .96–1.00；F160 flat +1.25/零杆+1.13/反向+0.89/转向横移无效/space 后+0.49；v449 flat 0.6→+1.73、1.2→+2.82、零杆保持 2.5s 仅滑 0.128m、反向−1.01、横移+0.82、转向+1.39rad、沙+3.28、泥−1.58、旧石阶 end y+4.73 z.53 up.98、lab 12s→x7.70 z.46 up.87、wide→9.72/.48、long→3.56/.42、flightC 1.0→−1.92、flightB 0.7→−5.46；v449→F160 行走中切 up 1.0；F160 顶→2 切 v449 零杆保持 moved .17；键/lane/tilt guard；静态审计；CLI smoke(v449 flat & F160 lab)。
- 限制：F160 只上梯/前向（旧石阶/平地转向倒车下梯不行→v449）；v449 满 W1.2 flightB/flightC 会掉（用 0.7/1.0）；wide/long 顶平台正下 steep 台阶会摔（下坡道 OK）；无 GETUP；STAND 后需 R/lane；无自动对正/停顶；无 gamepad/CSV/空翻/特技/AnyMotion；SIM_ONLY 未上真机/CPRO。
- 文档：`unified_fsm/README.md`（v2 详）、`docs/unified-fsm-f160-native-20261221.md`（v2）、老 README 顶部注记+历史（二十）；P3 `/home/robot/unified_fsm` 同步 + 新 GUI 重启（停老/旧新 GUI）；GitHub `main` + tag `unified-fsm-2models-20261221`；证据 `unified_fsm/eval/`。
- **2026-12-28（四十）新 FSM 默认权重改为 HIM-P9500-D05 student_048（D05-048）**：`DEFAULT_MODEL="him_p9500_d05"`（原 w3l_2000）；默认 `./run.sh` / `--model` 缺省 / `UnifiedFSM()` 默认 / HUD `[default]` 均为 D05-048（`HIM-P9500-D05 student_048 [default/SIM_ONLY/HOLD]`；r01 round48；HOLD/SIM_ONLY 研究非候选、不可真机；r01 64 轮最终 student_064 未纳入）；启动横幅 `[default] --model 默认 = HIM-P9500-D05 ...`、`[keys] W/默认=D05-048`；旧默认 `w3l_2000` 仍 `j` / `--model w3l_2000`；默认 lane 仍 spawn；九档环顺序/内容不变（D05 当前时 D-pad↑ 下一档 PP5）；`--model` 显式覆盖保留。测试 **103 OK / 2 FAIL**（2 已知 F160 lab+10°/flightB 楼梯）；default 测试 OK（`DEFAULT_MODEL=him_p9500_d05 f0.model=him_p9500_d05 cli_model=him_p9500_d05 rc=0 end=(+7.63,-7.77) FACTORY_STAND`）；HUD default=D05 OK；单窗口 AnyMotion 测试仍 OK。证据 `unified_fsm/eval/default_d05_20261228/`；文档 `docs/default-d05-20261228.md`。**P3 当前 GUI 623222（20:21:44 起）早于单窗口(20:25:57)与默认改动 → 需关窗重启 `./run.sh`**；重启后默认即 D05-048。SIM_ONLY。
- **2026-12-28（三十九）真正单窗口/单进程：新 FSM 内建 AnyMotion 模式**（用户反馈“anymotion 和 fsm 还是分开的”）：默认 `./run.sh` 新 FSM `F`/`R2+R3` → **关闭新 FSM viewer → 同一进程** `anymotion_single.run_anymotion_mode()`（旧 `as2w_fsm` 的 `Sim/FSM/LiveMotion/MotionPicker` 作为库 import；老 AS2-W 1.25ms plant；新 HUD 5 文字框 `MODE ANYMOTION [AS2-W 1.25ms plant]`、`ANYMOTION in the SAME new-FSM process`、picker `#... [family]`；`Y+1..104+Enter`、手柄 R2 层、`R2+L2` 或 `R2+R3` 播、`R2+L3` 预览、`□100 △82 ○70 L1 103 R1 94`；相机 `C/X/L3` `follow→chase→free`，`chase` 跟随机器人 yaw）→ `F`/`Esc`/关 AnyMotion 窗口 → 同进程重开新 FSM viewer，**权重/位姿/lane/状态保留**；**不再启老 FSM 进程/窗口**（exit42/run.sh fallback 保留）。`unified_fsm.py` GUI 主体包 `while True`（关闭→AnyMotion→continue 重开）；`anymotion_single.py` 新增；`gamepad` R2+R3→anymotion 不变；`test_anymotion_inline_entry` 改 single-window static（无 subprocess/gp.pause；`from anymotion_single import run_anymotion_mode`、`old.build`/`old.FSM`/`pickr.draw`/`set_texts`/`toggle_cam`）。测试 **103 OK / 2 FAIL**（2 已知 F160 楼梯）。Xvfb+pty：`F`→同进程 AnyMotion（`[AnyMotion] type 1..104 then Enter`、`y100`→`armed ['Q2Q_jump']`、`x`→camera chase、`F`→return→mode exited→新 FSM 重开）；`x` 先切 D05→`F`→`y100`→**`Q2Q_jump -> FACTORY_STAND pass=True`**→camera chase/free→`F` 返回；返回后新 CSV 仍 him_p9500_d05(670 行)，证权重/状态保留。证据 `unified_fsm/eval/single_window_anymotion_20261228/`；文档 `docs/single-window-anymotion-20261228.md`。P3 新代码 20:25:57 上传；**当前 GUI PID 623222(20:21:44 起) 早于上传→仍是上一版，需关窗重启 `./run.sh`**；测试清理误删当前会话 CSV，已从 `/proc/623222/fd/13` 恢复部分到 `logs/gui_20261228_202146.recovered.csv`（611 行至 20:33；其余 unlinked，重启新 CSV）。SIM_ONLY；AnyMotion 阶段仍老 AS2-W plant（新 FSM 暂停），不能在该模式切新权重；返回保留原权重。
- **2026-12-28（三十八）一个 FSM 会话：权重 + AnyMotion（暂停/恢复，不丢状态）+ 视角切换/跟随**：默认 `./run.sh` 新 FSM 同进程兼顾三件事。**`F`/`R2+R3` 不再 exit/重置**：`vstate["paused"]`+`gp.pause()`（清 actions/axes、drain）+ stdin 不读 → `subprocess.run(bash old/run.sh --unified-pad)` 前台老 AS2-W AnyMotion 子窗口 → 关闭子窗口 → `gp.resume()` 清 stale → **原地恢复新 FSM（权重/位姿/lane/相机保留，无 reset）**；exit42+marker+run.sh 循环保留兜底。**老 AnyMotion 窗口相机**：`x` / 手柄 `L3`（单按；R2+L3 仍预览）循环 **follow（旧 az315 第三人称位置跟随，默认）→ chase（az=机器人 yaw 平滑，−27°/−3.2）→ free（鼠标 orbit，lookat 跟随）**；`[view] camera -> …` 日志；`[keys]`/`[pad]` 加 `x`/`L3=视角`。新 FSM 相机 `C`/`L3` chase↔free、PS=stop 不变；新权重九档不变；AnyMotion 子窗口不能切新 F160-native 权重（老 plant 限制，可 `2`/`v`/`R3` 切老 v449/F160）。两窗口短暂并存（新 FSM 冻结后面/AnyMotion 前台；一次一个活动窗口/手柄读取者）。测试 **103 OK / 2 FAIL**（2 已知 F160 楼梯；test_anymotion_inline_entry 更新 pause/child/resume + old cam static；R2+R3；HUD）；Xvfb+pty 老窗口 `x`×3 → follow→chase→free→follow；新 FSM `F`→暂停子窗口→AnyMotion `[AnyMotion] Y+1..104+Enter`+`x`×3→chase/free/follow；终止子进程→`[anymotion] AnyMotion 窗口关闭 → 恢复新 FSM（权重/位姿/相机保留）`。证据 `unified_fsm/eval/anymotion_camera_20261228/`；文档 `docs/unified-camera-anymotion-20261228.md`。**P3 当前 GUI PID 609504（19:57:31 起）晚于上传（新 19:54:22/老 19:55:45）→ 已加载全部新功能**。SIM_ONLY。
- **2026-12-28（三十七）新 FSM 默认 `./run.sh` 直接带 AnyMotion（F / R2+R3；as2w_fsm 式文字提示）**：默认新 FSM 窗口顶部中央 HUD 增 **`ANYMOTION F / R2+R3 → 老 AS2-W 窗口 (Y+1..104+Enter R2+←/→ 选动作 R2+↑/↓ 家族 R2+L2/R3 播 R2+L3 预览)`**，终端 `[anymotion] 内建入口...`；按**键盘 F / 手柄 R2+R3** → 新 FSM sentinel+exit42 → `run.sh` 自动启老 AS2-W AnyMotion 窗口（`--unified-pad`；`[AnyMotion] Y + 1..104 + Enter ...`、`Hold R2...`、picker 标签）→ 关闭窗口自动回新 FSM（run.sh 循环；一次只一个窗口/手柄读取者，不抢手柄；新窗口 R2 安全锁定、R2+R3=切 AnyMotion；老窗口 R2 层 AnyMotion）。`--anymotion-menu`/`--legacy-as2w`/`--anymotion`/`--list-anymotion` 直达保留；`AS2W_LEGACY_DIR` 可指定；`run.sh` 修复不向老 FSM 传新 flag `--anymotion-menu`（改 `--unified-pad`），sentinel marker 防 GL teardown rc139。新增 `test_anymotion_inline_entry`、gamepad R2+R3→anymotion、HUD 5 文字框/ANYMOTION；测试 **103 OK / 2 FAIL**（2 已知 F160 楼梯）；Xvfb 默认 banner 无 overlay error；Xvfb+pty 按 F 实际切到老 AnyMotion 窗口（日志 `[AnyMotion] Y + 1..104 + Enter` 等）。证据 `unified_fsm/eval/anymotion_inline_20261228/`；文档 `docs/anymotion-inline-20261228.md`。**P3 当前 GUI PID 594469（19:21:10 起）早于上传（19:35–19:39），仍不含 inline 切换**（19:41 活跃测试 D05，未打断）→ 关窗重启 `./run.sh` 后按 F/R2+R3。SIM_ONLY；切换丢弃新 FSM 当前状态（回新 FSM 为 READY 默认）。
- **2026-12-28（三十六）新 FSM 加入 HIM-P9500-D05 r01 joint01 student_048（HOLD/SIM_ONLY）**：用户指定 P3 `/home/robot/as2w-him-p9500-d05-20261228/r01/joint01/student_048.onnx`；ONNX `66fcab56…`、PT `8f971b6e…`、runtime `b4a9dc36…`、`policy_id HIM-P9500-D05-joint01-student_048`、`training_contract 41b36f82…`、parent D03 `efef337a…`/`019d7961…`、critic stale；`actual_runtime_flags` 与 D04 逐项相等（HIM342/NO-CLAMP ±1000/满W vx .80/vy±.40/wz±1.0/z slow .40）。D05 = D04 配方 + 下坡转向课程（79 下坡 env、36 转向、−10/-15/-20° 各12、峰 .35–1.0 rad/s）；**r01 已完成 64 轮（END 19:08，complete_training true、updates 89600）**；**048 是 round48 中间点**，最终 `student_064` 也在 P3 未加入（高姿态158/早停2/平地80/推扰37/下坡68 退化）。新增 `models/him_p9500_d05/`、`eval/him_p9500_d05/`（P3 STATUS/round_048/student_048/START/END + 源 README/precheck/schedule/prepare）、`docs/him-p9500-d05-student048-20261228.md`。选择：**`x`=HIM-D05-048** / `--model him_p9500_d05`（别名 d05/student_048）/ `--policy-him-d05` / **D-pad↑ 九档**（…D04-032→D05-048→PP5→2000）；默认仍 w3l_2000；HUD `HIM-P9500-D05 student_048 [SIM_ONLY/HOLD]`。P3 STATUS：零速 45.00/前 .8 44.77/倒 .8 44.76 cm、高姿态160/160、早停0/160、跟踪88/160、平地综合88/160、短上95/96、长上40/48、短下96/96、长下48/48、上坡72/72、**下坡71/72**、**推扰40/48**、初倾24/24（较 D04 下坡66→71、推扰32→40；长上仍40）。FSM 烟测：flat 满W3s dx+2.55 vx_med .94 up .999 **z_med .362（偏低，与 Isaac 高姿态160 有 sim2sim 差异，留观）**；flat2.5s z_med .362 dx 2.08；CLI flat→FS x7.63 z.45；lab --slow→FS z .92 up .96；**wide 满W→FS z .94 up .95 稳（D04 在此摔）**。测试 **102 OK / 2 FAIL**（2 已知 F160 楼梯；D05 2 条 + W3 key/clamp/CLI、D-pad 9、HUD 全过）。**P3 当前 GUI PID 571507（18:26:11 启动）已含 PP5/统一手柄但不含 D05（19:15:57 上传）**；19:17 CSV 活跃（未打断）→关窗重启 `./run.sh --lane lab` 后按 `x` 测试。HOLD 非候选/不可真机/不替换 D04/PP5/032/交付包。tag `unified-fsm-him-p9500-d05-20261228`。
- **2026-12-28（三十五）新 FSM 加入 HIM-D04-032-PP5 稳定优先高度过渡复合控制器（HOLD/SIM_ONLY）**：用户 zip `03-仿真sim2sim/仿真证据/HIM-032-稳定优先过渡-20261228/HIM-D04-032-PP5-SIM_ONLY-20261228.zip`（SHA `f743b754…`，1.62 MB）。**不是单权重**：high=D04 s032（0a7eb835…）+ stable=D01 dag2（a3d905fe…）+ slow=D03 ppo_0100（019d7961…，新增 `models/him_p9500_d03`；runtime 075d217c…）+ 原样 `pp5.py`（19d95955…）；三模型共享同一 342 历史（d04.obs）、实际融合动作回填 last_action；leg=default+.25a、wheel=10a；NO-CLAMP ±1000。新增 `rc2_pp5/`、`pp5_pilot.py`、`models/him_d04_pp5/README.md`、`eval/pp5/`（原 zip/README/manifest/summary/extended/risks/per_case/verify/audit/report）+ `docs/him-d04-pp5-20261228.md`。选择：**`t`=PP5** / `--model him_d04_pp5`（别名 pp5/d04_pp5）/ `--policy-him-d03` / **D-pad↑ 八档**（…D04-032→PP5→2000）；默认仍 w3l_2000；HUD `HIM-D04-032-PP5 [SIM_ONLY/HOLD]`。原包 README（360 局）：mesh 212→340/360、GUI 209→349/360；跌倒 51→0/38→0；两段下坡转向 16/16；高度波动 19.60→4.90/18.69→4.36 cm；连续上梯平台下坡转向 12/16、16/16；上梯 48/48；零杆 10s 漂移 3.78/1.89 mm；**未解决短梯轮速连续越线 78/360、腿目标越界、上梯姿态低≈34.5–34.7 cm、坡上让高、转向变柔、反向下坡 12/16；旧四级 111→110/112；critic 未重训**；HOLD 非候选/不可真机/不替换交付包。FSM 烟测：flat 满W 3s z_med .453 dx+2.53 vx_med .88（同 D04）；flat 2s+零杆 1.5s zero_dx .109 m；lab --slow→FS z .86；**wide 满W 4s→FS z .94 up .94 稳（D04 在此摔）**；共享 history 断言通过。测试 **100 OK / 2 FAIL**（2 已知 F160 楼梯）；D-pad 8 循环/HUD/CLI/W3 clamp 含 PP5。**P3 当前 GUI PID 540523（17:27:33 启动）早于 PP5 上传（18:1x），仍未加载 PP5**（18:13 活跃测试，未打断）；需关窗重启 `./run.sh --lane lab` 后按 `t` 测试。tag `unified-fsm-pp5-20261228`。
- **2026-12-28（三十四）统一手柄层设为默认 `./run.sh`**：老 FSM `as2w_fsm.py` 的 `--unified-pad` 改为默认 ON（`./run.sh` 无需任何参数即统一层；Xvfb 默认打印 `[pad] --unified-pad ...`；`./run.sh --legacy-pad` 才恢复旧 D-pad 小动作 + L1/R1 侧空翻/后空翻；R2 AnyMotion 层两种都保留）；旧 `run.sh`/新 `unified_fsm/run.sh` 头部说明更新；老 FSM `[pad]` 映射提示在 unified 模式改为无冲突版。新 FSM `./run.sh` 原本默认即统一层（默认权重/lane 未改：`w3l_2000`/`spawn`；D04 用 `y`/`--model him_p9500_d04`）。老 FSM `tests/test_gamepad_unit.py` 仍 ALL PASS + UNIFIED PAD GUEST PASS；`./run.sh --headless` v449→FS OK。**P3 当前 GUI PID 540523（17:27:33 启动）已加载统一层**（`gamepad.py` mtime 17:09:16；CSV `gui_20261228_172735.csv` 活跃；旧 PID 519139 已退出）。证据 `unified_fsm/eval/gamepad_unified_20261228/`。
- **2026-12-28（三十三）统一遥控手柄层（DualSense）解决新 FSM/legacy AnyMotion 冲突**：根因 = 新 FSM 不读 R2（R2+←/→ 改 lane、R2+↑ 改权重、R2+L2 fine）+ 两窗口同键不同义（新 △=F160/R3 不用/PS=相机；旧 R3=F160/△=getup/PS=stop/L1R1=空翻/D-pad=jump）。方案：**R2=唯一 AnyMotion/legacy 层**；新 FSM 正常窗口按住 R2 = 安全锁定（松杆、忽略所有方向/按键、L2 不 fine、不改 lane/权重/模型），SYN_REPORT 整包解码防同包乱序；基础层对齐 **R3=F160 合一、△=getup（新 V12/legacy S8）、○=stand、×/PS=stop、L2 fine、□=平地合一（新 v454/legacy v449）、L3=新窗口相机**；L1/R1 & D-pad←→=lane、D-pad↑=权重7档、D-pad↓=spawn；legacy wrapper 自动给老 FSM 加 **`--unified-pad`**（基础 D-pad/L1R1 禁用，R2 层保留：R2+←/→ browse、R2+↑/↓ family、R2+L2/R3 play、R2+L3 preview、R2+□100 △82 ○70 L1 103 R1 94；旧 FSM 独立启动默认不变）。新 FSM 测试 **98 OK / 2 FAIL**（2 已知 F160 楼梯；+R2 safe-lock 报告；mapping/static/pad actions 更新 △getup）；旧 FSM `tests/test_gamepad_unit.py` ALL PASS + UNIFIED PAD GUEST LOGIC PASSED；legacy headless/Xvfb OK。详表 `docs/gamepad-unified-20261228.md`、证据 `unified_fsm/eval/gamepad_unified_20261228/`。**P3 当前 GUI PID 519139（16:50:39 起）仍是旧映射，新代码已上传、关窗重启后生效（未打断用户）**；SIM_ONLY。
- **2026-12-28（三十二）新 FSM 加入 HIM-P9500-D04 student_032（用户当前唯一首选真机候选；原始 round32 权重，非 avg_032；HOLD/SIM_ONLY 暂不建议真机）**：ONNX `0a7eb835…`、PT `928276c6…`、runtime `44e2f181…`（P3 `/home/robot/as2w-him-p9500-d04-20261228/joint01/`；本地 `02-训练/权重与checkpoint/HIM-P9500-D04-SIM_ONLY-20261228/`）。`models/him_p9500_d04/` + `eval/him_p9500_d04/`（P3 STATUS/round_032/student_032 证据）+ `docs/him-p9500-d04-student032-20261228.md`。选择：**`y`=D04-032** / `--model him_p9500_d04`（别名 `d04`/`student_032`）/ `--policy-him-d04` / **D-pad↑ 七档**（…A500→HIM-D01→HIM-D04-032→2000）；默认仍 `w3l_2000`；HUD `HIM-P9500-D04 student_032 [SIM_ONLY/HOLD]`。HIM342 合同与 D01 dag2 同（仅权重/policy_id；实测轮 dq、NO-CLAMP ±1000、满W vx .80、vy±.40、wz±1.0、z slow .40）。用户复核：平地高度160/160、髋160/160、跟踪88/160、固定平地早停2、短楼梯96/96、长楼梯40/48、实景48/48、新起点63/64、PD峰46.23 Nm、下坡66/72、推扰32/48；**暂不建议真机**（高速平地早停2、推扰32/48、过渡姿态门未过、部署前 HIM342 逐拍对齐且不可套 P9500 控制配置；critic stale；长训继续，不替换 32）。FSM 烟测 flat 满 W3s→FS x7.40 up1.0 **z_med .453 高姿态**（D01 z≈.35）dx+2.53 vx_med .88；lab --slow 8s→FS z .89 up .96；wide 满 W4s→FS→PASSIVE（摔，同 D01）。测试 **97 OK / 2 FAIL**（2 已知 F160 楼梯）；D04 两条新报告+key/clamp/CLI/D-pad7/HUD 全过；**用户 16:50:39 重启的 P3 GUI PID 519139 已加载 D04（CSV 已见 him_p9500_d04 lab 行走，z≈.450）**；tag `unified-fsm-him-p9500-d04-20261228`。
- **2026-12-28（三十一）新 FSM 集成老 as2w_fsm 的 AnyMotion + 合一模型（legacy AS2-W 模式）**：AnyMotion release v010 与老 v449/F160 必须在老 AS2-W 1.25 ms 力矩 plant（`anymotion_fsm.LiveMotion` 断言；F160-native plant 上不可直接跑），故新增新 FSM 入口 `--legacy-as2w`（老窗口：2=v449 / v=R3=F160 + AnyMotion Y+编号+Enter；手柄 R2+方向+L2/R3 选择）、`--anymotion-menu`、`--anymotion 100,94,82`、`--list-anymotion`，转发到老 `as2w_fsm`（同仓库根/`/home/robot/as2w_fsm`；`AS2W_LEGACY_DIR` 可指定）；正常新 FSM 模式不变。老 FSM 的 AnyMotion live 改动与资产（anymotion_fsm/pad、tools/anymotion_core、assets/anymotion release_v010.onnx 31MB/104 reference、eval/anymotion_live_20261227、dualsense*、test_anymotion_*）随本次提交。新增 `test_legacy_as2w_wrapper`：list 104、`--anymotion 100` Q2Q_jump→FS pass、`--legacy-as2w --headless` v449 FLATWALK→FS 与 F160WALK→FS 通过；Xvfb `--legacy-as2w`/`--anymotion-menu` 窗口启动烟测通过。综合 **95 OK / 2 FAIL**（2 已知 F160 楼梯）；证据 `unified_fsm/eval/legacy_anymotion/`；文档 `docs/legacy-as2w-anymotion-20261228.md`。**SIM_ONLY，AnyMotion/老 S8/老 v449/F160 未真机放行；新 FSM 正常模式（V12/HIM 等）不变**。
- **2026-12-28（三十）新 FSM 加入 HIM-P9500-D01-dag2（P1_500 HIMLoco + P9500 快速蒸馏权重，研究/SIM_ONLY）**：ONNX `a3d905fe…`、PT `5767051d…`（`02-训练/权重与checkpoint/HIM-P9500-D01-SIM_ONLY-20261228`）；`models/him_p9500_dag2/` + `eval/him_p9500_dag2/` + `docs/him-p9500-dag2-20261228.md`。选择：**`h`=HIM-P9500** / `--model him_p9500_dag2` / **D-pad↑ 六档循环 2000→3500→4000→7000→A500→HIM-P9500→2000**；默认仍 `w3l_2000`；HUD `HIM-P9500-D01-dag2 [SIM_ONLY]`。合同：HIM342 单 342→16（原 HIM 估计器+actor+Head24；不加载 P9500/phase/gait/heading）；实测轮 dq×.05、leg .25/wheel 10/alpha 1.0、**NO-CLAMP 轮 ±1000**（HIM/7000/A500；2000/3500/4000/legacy ±12）；FSM 满 W vx **0.80**、S −.80、vy ±.40、wz ±1.0、z slow .40。Isaac 同条件（源 README）：平地早停 3/162、上楼 32/32、下楼 32/32、上坡 7/24、下坡 24/24；独立 ONNX 0.40 楼61/64、0.75 楼64/64、0.40 坡40/48、0.75 坡44/48、长程平地0/64；**已知 0.8 实测≈.60、wz .9→≈.62、15/20°上坡未按时、深蹲(.352/.311)、下楼冲击2317N待定位、critic未拟合**；SIM_ONLY 非候选未真机放行。FSM 烟测：flat 满 W 3 s→FS x7.16 up .997 z_end .35；lab --slow 8 s→FS z .973 up .979；**wide 满 W 4 s→FS→PASSIVE（摔）**。测试 **93 OK / 2 FAIL**（2 已知 F160 楼梯）；D-pad 六档/键h/CLI/轮限幅/pilot reset/HUD 全部通过；V12 起身 5/5 不变。P3 GUI 重启 **PID 424897**（log `gui_20261228_133712.csv`，0 error）；tag `unified-fsm-him-p9500-dag2-20261228`。
- **2026-12-28（二十九）新 FSM 起身换成 AS2W_RL_V12（rc2；替换 S8 fast）**：用户提供 `S8_live_audit/rc2/AS2W_RL_V12_SIM.zip`（SHA `706d2ad3…`）；新增 `rc2_v12/`（selected.pt/righting/landing/contact11/compliance/policy_v10/control12_fsm.cpp/.so）+ `v12_getup.py`。`control12_fsm.cpp` 由原 control12 改为加载 FSM 世界（`env/world_f160.xml`/`--world`，无 wide ledge/mode/摩擦/重力覆写），800 Hz 本地环保留；端口 wide 对拍 V12_A 行0–3 reached 6.52/6.28/14.20/15.32 s 完全一致。V12 自动 getup：flat roll150/180 14.32 s、ctrl_200 9.64 s、lab v454 6.44 s、wide A500 14.40 s → FS 15 ticks→重接（peak .771–.916、speed 2.20–4.29、over≤.0056、retry 0）；READY upright `u` 直接 FS（不折叠）；自动/重接/HUD/权重不变。S8 文件归档、`verify_adapt.py`→`verify_adapt_s8_legacy.py`；**`verify_v12.py` 5/5 PASS**；综合测试 **91 OK / 2 FAIL**（2 已知 F160 楼梯；S8 getup 测试换成 V12）。V12 仍 SIM_ONLY 未真机放行（REPORT 1920 例 85.26%、11 cm 台阶 114/217；FSM 仅集成 5 例+测试，非全矩阵）。P3 GUI 重启加载 V12；tag `unified-fsm-v12-getup-20261228`。
- **2026-12-26（二十八）取回 P3 最新 GUI 会话日志（12:50:54–14:14:48）**：`unified_fsm/eval/p3_gui_20261226_125054_r09a_500.csv`（247,632×37 / 36.8 MB，SHA `dec9e505…`）+ terminal log（`5cd26ccb…`）+ events.csv + summary.md。测试：D-pad↑ 连续 4 次 `2000→3500→4000→7000→A500`（F160WALK 中切换成功；3500/4000/7000 各约 1 s，A500 接管）；A500 lab 摔→PASSIVE→自动 GETUP 18.1 s + HOLD 2 s→FS 15 ticks→**自动重接 A500**（log `auto weight re-attach armed: r09a_500`）→再走 35.4 s 上 lab 台阶→台阶上摔（z 1.40；auto_used 已用，未自动起身）→R1→wide→A500 再走 12.4 s→wide 摔→自动 GETUP 进行 9.0 s 时窗口关闭截断（非失败判定）。共 3 摔全为 A500；GETUP 1356 ticks；FS 15 ticks；0 error/0 overlay error；`pad_actions=[w3_toggle×4, lane_next]`。会话结束（14:14:48），当前 P3 无 GUI 进程。
- **2026-12-26（二十七）新 FSM 加入 A500（r09A_500 = `w3Q_500`，r09A Stage A 恢复）**：来源 `w3_r09/ckpt/w3Q_500`（ONNX `ae525a6fbf2cbbcf1f36dffde12c66d00bee8684bbd2c677b81cc887247df51e`；model `50e0c227324b23ff320aca3d7b26eb755b4b589f9d93b1f046ec78bce0783904`）；`models/r09a_500/` + `eval/r09a_500/`。选择：**键盘 `p`=A500** / `--model r09a_500` / **手柄 D-pad↑ 五档循环 2000→3500→4000→7000→A500→2000**（非循环→2000）；默认仍 `w3l_2000`。**NO-CLAMP 轮合同**：A500 与 7000 同 `ctrllimited=False ±1000`；2000/3500/4000/legacy ±12；切换/reset 恢复（测试往返验证）。r09A：HOLD=[]；A108 108/108、B 108/108、flat 179、stairs 12、lab/long 24/24、slope fwd173/iso47；旧门 formal 未过 strict6/gait7、four_leg 1/10、down_08/12/16 24/24 摔、down_fwd 0/6、current lane_min .344；Stage A 硬项 9 过/7 未过、**Stage B 门禁未过、研究权重非候选、不晋级**；r09 基线仍 w3N_7500；**4000 部署包不变**；SIM_ONLY 不可真机。烟测：flat 满 W x 6.356（no-clamp max|c| 8.607）；lab --slow→FS z .916 up .976；wide→FS z .777；stones→FS z .655 up 1.0；CLI/tests 通过。**综合 91 OK / 2 FAIL**（2 已知 F160 楼梯）；HUD 增加 `A500 [r09A w3Q no-clamp]` 与 `p=A500` 提示。P3 GUI 重启 **PID 3320005**（log `gui_20261226_125054.csv`，0 error/0 overlay error）。tag `unified-fsm-a500-r09a-20261226`。
- **2026-12-25（二十六）加入 W3N_7000（`w3l_7000`，r07 低速楼梯、NO-CLAMP 轮合同）+ 界面 HUD 当前模型显示**：7000 来源 `w3_r07/ckpt/w3N_7000`（ONNX `e0a94a81…`、model `3ebd15f1…`）；`models/w3l_7000/` + `eval/w3l_7000/`。选择：**`i`=w3L_7000** / `--model w3l_7000` / **手柄 D-pad↑ 四档循环 2000→3500→4000→7000→2000**（非 W3→2000）；默认仍 `w3l_2000`。**轮合同按模型隔离**：7000 = r07 NO-CLAMP（`ctrllimited=False, ctrlrange=±1000`）；2000/3500/4000/legacy 仍 ±12（`ctrllimited=True`）；`_set_wheel_limit` 切换/reset 正确恢复（测试逐项验证）。7000 定位低速上台阶专精（A108/B 108/108、stairs12、lab/long 30/30、slope171、flat177），但旧门 formal 未过 strict6/gait6、下台阶 8/12/16 24/24 摔、fwd0.8 0/12、四腿0/10、value rough .623/flat .6795 → **研究权重、非候选、SIM_ONLY、不可真机**；4000 部署包不变。**界面 HUD**：MuJoCo `Handle.set_texts` 左上大字当前 `MODEL`、右上 `STATE/LANE`、左下切换键/自动起身重接提示、右下 cmd/up/z/t；切换模型实时更新（实拍 `eval/w3l_7000/hud_live_20261225_lab.png` 显示 W3L_4000；`test_hud_overlay` 通过）。综合测试 **91 OK / 2 FAIL**（2 已知 F160 楼梯）；P3 GUI 重启 PID 1934786（log `gui_20261225_192408.csv`，0 error/0 overlay error）；7000 烟测 flat/wide/stones/lab-slow。tag `unified-fsm-w3l7000-hud-20261225`。
- **2026-12-25（二十五）新 FSM 加入 `w3L_4000`（部署交付候选）**：来源 `w3_deploy_delivery_20261225`（zip SHA `a4b1ba13…`；ONNX `fa9a9491d35f3f…`；model `d74ef955…`）；`models/w3l_4000/` + `eval/w3l_4000_deploy/`；同 W2/W3 342/16 合同，**轮目标 ±12 rad/s 合同**（FSM `wheel_ctrlrange=12.0` 一直匹配；flat 满 W wheel ctrl 峰值 8.70）；**默认仍 `w3l_2000`**；**`l` = w3L_4000**、`--model w3l_4000`；**手柄 D-pad↑ 三档循环 2000→3500→4000→2000**（其它→2000）。测试 89 OK/2 FAIL（2 已知 F160 楼梯；4000 CLI flat 满 W→FS x+6.49、键位/D-pad 循环通过）；烟测 flat/wide/stones/lab-slow 通过（FS z .775/.668/.964）；4000 旧门 formal 未过 strict7/gait11/long23、四腿0/10、fwd0.8 0/6、down 8/12/16 24/24 摔、stones .358，**SIM_ONLY 非最终不可真机**。P3 GUI 重启 PID 1835868（log `gui_20261225_124649.csv`，0 error）。tag `unified-fsm-w3l4000-20261225`。
- **2026-12-25（二十四）手柄 D-pad ↑ 切换 W3 权重**：默认 `w3l_2000` 不变；**手柄 `D-pad ↑` = 切换 W3 权重 `w3l_2000 ↔ w3l_3500`**（当前非 W3 → `w3l_2000`）；原 `D-pad ↑` 重置合并到 `Start`（键盘 R 仍重置）；其它键不变（□=v454 △=F160 ○=站定 ×=松杆 Select=被动 Start=重置 L1/R1/D-pad←→=lane D-pad↓=spawn PS=视角 L2=精细）；键盘 `j`/`k`、`--model` 保留。`test_gamepad` 增 D-pad↑ 映射与 W3 toggle 往返检查；综合测试 89 OK / 2 FAIL（2 已知 F160 楼梯）。tag `unified-fsm-w3-gamepad-toggle-20261225`。
- **2026-12-25（二十三）自动起身后重新接入权重（post-getup weight re-attach）**：在另一个 agent 的 `proprio_r1`（无航向保持/无图外接触限位；P3 candidate `c49887a0…`）上增量：guard 摔倒前记录行走权重 `resume_model`；自动起身成功 → FACTORY_STAND 后 arm；非 F160 稳定 15 ticks（0.30 s）或摇杆已推即自动 `_enter_walk` 重接原权重（pilot 历史/EMA/last_action reset；无 R、无 lane/位姿重置；W3/W2/v454/v449 零杆实测安全）；F160 直连零杆会前移，停在 FS 等前进摇杆才唤醒；FS 窗口按 `j/k/2/b/m/n/v` 切权重并重接、`0` 取消；手动 u/8 不 arm；普通 STAND 仍须 R/READY；每次 reset 仍至多一次自动起身。**测试 89 OK / 2 FAIL**（+3 post-getup：v454 roll150 自动重接、自然两摔 ctrl_200/v454 重接、W3L_2000 自动重接+FS 按 k→w3l_3500+F160 前进唤醒；2 FAIL 为已知 F160 lab+10°/flightB 楼梯）；`verify_adapt.py` 27/27 + CANCEL OK（FS 15 ticks → FLATWALK v454 重接）；`test_proprio.py` PASS。P3 GUI 默认 W3 重启（log `gui_20261225_103224.csv`，0 error）。未纳入本地未文档化的 wheel-free r2 试改（5 旧测试回归）；旧 `as2w_fsm` 未动；S8 fast 不改。tag `unified-fsm-w3-post-getup-reattach-20261225`。
- **2026-12-25（二十二）新 FSM 基础权重换成 W3.2-long `w3L_2000`；`j`/`k` 切换 w3L_2000 ↔ w3L_3500**：`DEFAULT_MODEL="w3l_2000"`（ONNX `2a3d1023…`、model `c90db600…`）；新增 `w3L_3500`（`bc5edeed…`/`0075be5d…`）；W3 与 W2 同 342/16 合同（已核对 env 与 OwnObserver），复用 W2Pilot；W3 包线 full W→vx .70 / full S→−.70 / vy ±.40 / wz ±.90（`--w3-fwd-max` .70；z 慢速 .35，上梯用 z）；`j`=2000、`k`=3500，`2/v/b/m/n` 等不变；CLI `--model w3l_2000|w3l_3500`、`--policy-w3l-*`。测试 **88 OK/0 FAIL**（+2 W3 default/j/k/flat CLI）；烟测 flat full W→FS x+6.51（2000）/+6.49（3500）、wide→FS z .775、stones(3500)→FS z .653、lab `--slow`→FS z .930、**lab 满 W(0.70) 会摔**。P3 GUI 默认 W3 重启 PID 1610438（log `gui_20261225_092722.csv`，0 error）。W3 两包为 **checkpoint-only 候选、非最终验收、SIM_ONLY 不可真机**（2000：旧门 failed strict,gait、四腿 9/10；3500：另 long/strict/slope/outside 16、current rough_stones .271）。交付证据 `eval/w3_delivery_20261225/`；文档 `docs/unified-fsm-w3-models-20261225.md`。旧 `as2w_fsm` 未动；S8 fast 不变。tag `unified-fsm-w3-default-20261225`。
- **2026-12-24（二十一）新 FSM 起身逻辑换成 `S8_live_audit/fast` 候选**：`getup.hpp` = fast.hpp（SHA `6bb0684d…`；原 base `2c1b443e…` 保存为 `getup_s8_2c1b443e.hpp`）；新增 `s8_fast_drive.py`（drive.py 本地限幅/斜率/限位/卸载/功率/振荡 latch port）；`_step_getup`：READY/腹趴 fast 路径 = fast.hpp Output + FastDrive + matrix 膝卸载窗口/静载补偿；背面/侧面/仍运动摔倒 = `f160_roll` 预处理 + fast S8（旧 torque limiter，保留 27/27）；entry 已越限时 initial envelope。未加人工延迟队列（FSM 零延迟；handoff 8–10 ms 队列留在 matrix.py）。复验：READY HOLD 1.56 s→FS；PASSIVE UNLOAD→HOLD 5.74 s→FS；roll 5/5；roll+pitch 27/27 + CANCEL OK；自然两摔自动 FS（ctrl_200 flat / v454 lab，lab speed 5.70、over .00323、clip 618）；86 OK/0 FAIL；handoff verify main 165/165、unseen 42/42（extra 6/12、boundary 7/12、extended 1/6）；候选 **验收未通过、仅 SIM_ONLY、不可真机**。默认权重仍 ctrl_200；旧 `as2w_fsm` 仍 base S8。P3 GUI PID 1144789（log `gui_20261224_205459.csv`，0 error）。tag `unified-fsm-s8-fast-20261224`。
- **2026-12-24（二十）新 FSM 默认行走权重改为 `ctrl_200`**：`DEFAULT_MODEL="ctrl_200"`（W2.5 S1 对照臂 stage-200；`models/w2_ctrl_200/policy.onnx` SHA `6526562a…2fa3`、`model.pt` `28eed976…9cd9`；W2 合同；SIM_ONLY 非候选）；`./run.sh` 不带 `--model` 默认 ctrl_200；`W` 从 READY / `FLATWALK` 脚本用当前模型；`--model` help/banner 增 `[default]`/`W/默认=ctrl_200`。回 v454 K1012：`2`/□ 或 `--model v454`；`b/m/n/v/2` 等其它权重保留。S8 起身不变（`u`/`8`/guard 自动；`getup.hpp 2c1b443e…` + `f160_roll.py`）。测试 **86 OK/0 FAIL**（+1 默认模型：DEFAULT_MODEL/fresh FSM/CLI 不带 `--model` `FLATWALK:3.0` → model=ctrl_200、FS x=+5.73）；P3 GUI 不带 `--model` 重启 PID 991937（`--lane lab`；log `logs/gui_20261224_191119.csv`；0 error）。旧 `as2w_fsm` 未改。tag `unified-fsm-default-ctrl200-20261224`。
- **2026-12-24（十九）F160 摔倒自动起身适配第一版合入启用**：交接 `F160_S8_SIM_ADAPT.zip`（SHA `006e970f…`；P3 `/home/robot/f160_s8_adapt`）→ 合入 `unified_fsm/` 并覆盖 `/home/robot/unified_fsm/`（备份 `unified_fsm_pre_s8f160_adapt_20261224.tar.gz`）。新增 `f160_roll.py`（背面/侧面 BRAKE→GATHER→BRACE→CENTER_F 预处理；背面不直接进 S8）+ 自动 guard 恢复（PASSIVE ≥1.2 s 且腿速<1.7/轮速<4/角速率<1 → 自动 GETUP；每 reset 至多 1 次；`u`/`8` 等待不跳过；`0`/Select 取消；STOP 手动重试）；GETUP 内 hip ±0.10；后大腿下限对齐 −1.30；`[F160_METRICS]`；F160 plant 仍原样（仅 GETUP dt 1.25 ms + qfrc）。独立复验：27/27 roll60–180×pitch0/±25 自动 FS 且保持 1 s；手动 roll 5/5；自然两摔自动恢复 FS（z .407/.408）；READY/腹趴对照通过；峰力矩 57.17%、腿速 3.73 rad/s、15/27 轻微原始越界 max 0.00210 rad、clip 0。测试 **85 OK/0 FAIL**（+3 auto 测试）；**仍 SIM_ONLY 不可真机**（未重测旧 S8 随机/强推全量）。P3 GUI PID 951915（log `logs/gui_20261224_190104.csv`，0 error）；旧 `as2w_fsm` S8 不变。tag `unified-fsm-s8-f160-auto-20261224`。
- **2026-12-24（十八）新 `unified_fsm` S8 起身适配完成并启用（F160 plant 验证通过）**：`u`=起身(S8)；`PASSIVE` 时 `8`/`O`/`○`=起身(S8)；脚本 `GETUP`；HOLD(50/2) 稳定 2.0 s → FACTORY_STAND；最多重试 2 次；41 s STOP→PASSIVE；`0` 取消/被动并恢复 dt/gains。**适配方式**：F160 原生 plant 不动（implicitfast/elliptic/impratio10、armature .01、frictionloss .5/.15、27.512 kg），仅 GETUP 期间 dt 5 ms→1.25 ms（800 Hz 内环 16 子步）+ 执行器临时旁路（`qfrc_applied=S8.torque`），离开恢复；S8 核心 `getup.hpp` 原样（`2c1b443e…`，无旧权重/ONNX）。实测：READY→u CAPTURE→CONFIRM→SOFTEN→HOLD(2.58 s)→FS（FS 后 z .455 up 1.0）；PASSIVE 2.2 s（z .209）→u CAPTURE→FOLD→RISE→CONFIRM→SOFTEN→HOLD→FS（z .412；FS 后 z .443 up .999）；隔离 bench 4.56 s / 8.04 s；CLI `PASSIVE:2.2,GETUP:10.0,FACTORY_STAND:1.0` 过；`0` cancel 恢复断言通过。测试 **82 OK/0 FAIL**；P3 GUI 重启 PID 929496（`--model ctrl_200 --lane lab`，log `logs/gui_20261224_184414.csv`，0 error）；S8 仍 SIM_ONLY 不可放行真机。tag `unified-fsm-s8-getup-20261224`。
- **2026-12-24（十七）老 `as2w_fsm` GETUP 换成 S8 统一起身**：`GetUpS8`（`getup.hpp` SHA `2c1b443e…`，反馈控制器不加载旧权重/ONNX；`s8_getup.py`+`s8_capi.cpp`+`build_s8.sh`+`getup.hpp`）在旧 FSM 原生 800Hz Euler motor plant 上跑：20ms 外环 + 1.25ms 内环力矩限幅；HOLD 50/2 稳定 2.0 s→FACTORY_STAND；重试 2 次；41 s STOP→阻尼。实测：站定 GETUP 4.0 s→S8 HOLD (z .432, up .9999)→FS；PASSIVE 摔落→(FOLD)→HOLD stable 2.0 s→FS (z .4479, up 1.0)；旧 getup 权重/其它状态未改；`eval/s8_getup_old_fsm_smoke.log`。**新 `unified_fsm` 未启用 S8**：F160 plant 与 S8 验证 plant 不一致，直接跑/legacy 重播种均 FOLD→STOP，已回退（新 FSM 保持 ctrl_200 版本、78 OK/0 FAIL、无 GETUP）；详见 `docs/s8-getup-integration-20261224.md`。S8 仍 SIM_ONLY 不可放行真机。tag `as2w-fsm-s8-getup-20261224`。
- **2026-12-24（十六）W2.5 S1 对照臂 `ctrl_200` 替换 C2_50 作为 FSM 里的 W2 试测权重**：`--model ctrl_200`（别名 ctrl200/s1ctrl/s1ctrl_200/w2/w2ctrl；**键 `b`→ctrl_200**；`CTRL_200WALK`；`--w2-fwd-max` 1.20；`z` 慢速×0.5→0.60）；C2_50 保留 `--model c2_50`/键 `m`；soup75 键 `n`。ONNX SHA **`6526562a…2fa3`**（model.pt `28eed976…`）；资产 `models/w2_ctrl_200/`、证据 `eval/w2_ctrl_200/`（W2.5 评估/108 表/报告/probe）。**同 W2 合同**（342/16、cmd×[2,2,.25]、leg .25、wheel 10、alpha1、无 cap/soft、55/2、轮 kd2、settle=0、heading hold）。**S1 研究判负**：ctrl_200 是对照臂、无阶段过研究门、`promotable=false/continue_training=false`、SIM_ONLY 不可真机。W2.5 eval：flat 30/30、strict 8/9（knee_x）、gait 11/15、lab 6/6、long 5/6 .45 & 6/6 .6+、wide/stones 6/6、flightB 2/6 .45 1/6 .6、flightC 1/6 .45 2/6 .6、第二仿真器 stairs/down 0/2；108 扩展 ctrl 98/108（C2_50 66/72；trt 90/108）。FSM 实测：flat .3→vx .32、full 1.2→.61、reverse/strafe/turn/zero 全过；**lab 1.2 4.7 s、long 1.2 6.1 s、wide .6 9.0 s、stones .6 6.5 s → FS**；**flightB .6 8 s 单次到 FS（W2.5 1/6 不当作通过）**；flightC 掉。测试 **78 OK/0 FAIL**；GUI `--model ctrl_200 --lane lab`（PID 582595，log `logs/gui_20261224_152751.csv`）；**v454 仍默认**。tag `unified-fsm-w2-ctrl200-20261224`。
- **2026-12-24（十五）W2.4 C2_50 替换 soup75 作为 FSM 里的 W2 试测权重**：`--model c2_50`（别名 c2/w2/w2c2/w2c2_50；**键 `b`→c2_50**；`C2_50WALK`；`--w2-fwd-max` 1.20；`z` 慢速×0.5→0.60；`--policy-c2`）；`soup75` 保留 `--model soup75`/键 `n`（A/B）。C2_50 ONNX SHA **`bac33a72…b3ae1`**（= 本地/P3）；`models/w2_c2_50/` + `eval/w2_c2_50/`（W2.4 评估/probe）。同 W2 合同（342/16、cmd×[2,2,.25]、leg .25、wheel 10、alpha1、无 cap/soft、腿 55/2 轮 kd2、settle=0、heading hold）。W2.4 评估：flat 30/30、**strict flat 8/9（左前膝 knee_x 未过）**、gait 11/15、lab 6/6、long 6/6、wide/stones 6/6、stairs10/20 6/6、flightB 1–2/6、flightC 0–2/6、第二仿真器 stairs/down 0/2 → 非候选/SIM_ONLY/不可上真机。FSM 实测：flat straight .3→vx .32、full 1.2→vx .61、reverse/strafe/turn/zero 全过；**lab 1.2 4.7 s、long 1.2 6.1 s、wide .6 9.0 s、stones .6 6.5 s → FS 平台**；flightB 掉；flightC 单次到 FS（W2.4 2/6，不当作通过）。测试 **74 OK/0 FAIL**；GUI `--model c2_50 --lane lab`（PID 190530，log `logs/gui_20261224_101805.csv`）；**v454 仍默认**。tag `unified-fsm-w2-c2_50-20261224`。
- **2026-12-23（十四）W2.1 soup75 接入 FSM 试测**：`--model soup75`（别名 w2/w2soup75；键 `b`；`SOUP75WALK`；`--w2-fwd-max` 默认 1.20；`z` 慢速×0.5→0.60）；`W2Pilot` 独立 W2 合同（342 obs/6×57/无 memory；cmd×[2,2,.25]；leg .25；wheel 10；alpha 1.0；无 cap/soft；腿 55/2 轮 kd2；settle=0；heading hold、wz 优先）。ONNX SHA `90402542…`；资产 `models/w2_soup75/`（含 model.pt e0cab68e…）+ `eval/w2_soup75/`（合同/W2.1/W2.2 报告 + probe）。FSM 实测：flat straight .3→vx .31、**满 W 1.2→vx≈.61（平地饱和 ~0.6 m/s；比 v454 1.0 慢）**、reverse −.74/3s、strafe +.69、turn +.62 rad/2s、zero 保持；**lab 1.2 4.7 s、long .6 6.1 s、wide .6 9.0 s → FS 平台**；flightB/C 8 s 仍掉。测试 **70 OK/0 FAIL**；GUI 以 `--model soup75 --lane lab` 启动（PID 3659463，log `logs/gui_20261223_143606.csv`）；**v454 仍默认；W2.1 非候选、SIM_ONLY、未授权真机/部署**。W2.2 计划见 docs 2026-12-23 节（B 收尾→C 约束 PPO 20/50/100/200→DAgger flightB/C→统一门/FSM 验收）。tag `unified-fsm-w2-soup75-20261223`。
- **2026-12-22（十三）按 `deploy_k1012_m120_20261222_DRY_RUN_ONLY.tar.gz` 对齐**：包 `tree/models/k1012_m120/policy.onnx` SHA `f4e580e7…` 与旧 `v454r2.onnx` **同字节** → 运行时不变（默认 K1012 v454，平地不限速 1.2、vx≈1.00；上梯 z×0.5 / L2 / --slow / --fwd-max 0.8）。并入 `models/k1012_m120/{policy.onnx, native_policy.onnx, deploy.yaml, parity_tape.csv, tape_meta.json, README-K1012-M120-DEPLOY.md, provider_reference/}` 与 `eval/deploy_k1012_m120_20261222/`（README_交接、MANIFEST、SHA256SUMS、evidence）。`test_deploy_k1012_contract`: deploy.yaml 与运行时逐项一致（腿 55/2、轮 0/1 kd1 diag、default pos、342/16/mem4、ratios/leg .25/wheel 10/clip100、vx[-.8,1.2]/vy.4/wz.8、accel(4,3,6)/decel(5,3,6)、fall −.53、**无自动降速**）✔；gate: DRY_RUN_ONLY / SIM_ONLY / motion CLOSED / hardware=false / NOT_CLEARED / sim2sim missing；x86 CTest 2/2、HIP sign=1、C++ parity 378 帧×5 ✔。**不是 READY；未做 CPRO/HDC/低层/真机，未申请运动**。测试 **66 OK/0 FAIL**；P3 GUI PID 2871649（deploy 模型，log `logs/gui_20261222_163517.csv`）；GitHub tag `unified-fsm-k1012-deploy-dryrun-20261222`。
- **2026-12-22（十二）用户要求"平地策略不限速"：默认 FWD_MAX=1.20（flat vx≈1.00 m/s，3 s +2.82 m）；上梯显式慢速 z×0.5（→vx .60）/ 手柄按住 L2（×0.4→.48）/ `--slow` / `--fwd-max 0.8`**：flat 与 v449 parity 0；z ON→cmd .60/dx 1.73；上梯（z 慢速）lab 4.3 / wide 7.6 / long 5.4 / flightB 2.65 / flightC 3.3 s → 松杆 → 8 全 FS 平台；`--fwd-max 0.8` → 4.1/7.0/5.3/2.3/2.7 s；默认全 W 上梯会倾停（cap 扫 .80/.85 可上、.90+ 部分倾停、1.2 全倾停）；F160 直连不受 z 影响；`--slow` CLI；测试 **64 OK/0 FAIL**；P3 GUI PID 2784614（默认不限速，log `logs/gui_20261222_125717.csv`）；GitHub tag `unified-fsm-k1012-flat-unlimited-20261222`。
- **2026-12-22（十一）默认 K1012 v454 平地提速：全 W 上限 0.60→0.80**：用户"为什么平地速度这么慢"。原因：v454 包装平地分支虽=v449（旧 1.2→vx 1.0），但全 W 被压到 0.60 → vx≈0.61。改用 K1012 默认 `--fwd-max 0.80`：flat vx≈0.76 m/s（3 s +2.14 m vs 1.73；+24%）；上梯 .80 五梯 OK：drive lab 4.1 / wide 7.0 / long 5.3 / flightB 2.3 / flightC 2.7 s → 松杆 → 8 全 FS 平台（up_min .93–.99）；上梯安全上限 .80（.85 直线可但停窗窄；.90 long、1.0 lab/wide/long、1.2 全倾停）；`--fwd-max 1.2` 仅平地 old v449 原速 vx≈1.00（+2.82/3s），上梯会倾停勿用；`v454_old` 仍 0.60。router memory 自适应 1.2/.6 实测失败（memory 在梯中回翻）→ 放弃。测试 63 OK/0 FAIL；P3 GUI PID 2783749（默认 K1012/0.80，log `logs/gui_20261222_125334.csv`）；GitHub tag `unified-fsm-k1012-fwd080-20261222`。
- **2026-12-22（十）默认 v454r2 换成 K1012 m120 诊断版**：`unified_fsm/models/k1012_m120/`（v454r2.onnx SHA `f4e580e7…` = diagnostic_only；policy.onnx native `b8258567…`；manifest parent=v449/up=native/changed flat0 down0 up256；CLOSED/false）。默认 `2`/□/W = v454（K1012 m120 diagnostic，wheel **kd1 diagnostic**；flat/down=v449 不变；up=K1012 native）；`--model v454_old` 旧 v454r2（up=v453 F160）；`--model f160` v453 直连；`--model v449` legacy。**合同差异**：K1012 训练 wheel kd2/kp0、alpha .6、max wheel .65、cap .7558、jam_brake 0、native_wheel_servo true；diagnostic 按包是 for v454 FSM kd1 → **非训练等价**；不继承旧 flags；SIM_ONLY/motion_gate CLOSED/hardware_enabled false/未放行；左前腿承重姿态带内率 9.5% 待复核。实测（63 OK/0 FAIL）：flat 不变；满 W .60 上 lab/wide/long/flightB/flightC 全过（top_t 3.66/6.62/4.72/2.32/2.70 s；drive→松杆→8：4.3/7.6/5.4/2.65/3.3 s 全 FS 平台、up_min .93–.98）；vx1.2 全倾停；flightC 3.6 过冲掉；旧石阶仍 --model v449；v454_old lab OK。P3 GUI PID 2770381（默认 K1012）；GitHub tag `unified-fsm-k1012-m120-20261222`。
- **2026-12-21 晚（九）最新手柄 session（22:12:18–22:14:49）**：eval/p3_gui_user_gamepad_session_2212.csv（7453 行×37 列，1,461,368 bytes；真实 DualSense；spawn/v454/chase；只动摇杆无按键）：**全程无 PASSIVE**（FLATWALK 6746 / READY 707；upright min 0.57）；爬上 **long(z1.81) / lab(1.02) / flightC(0.73) / wide(1.23)**；t=89.76 在 long 下段 −y 边沿 (y=−6.05) pad=(0.985,−0.196,0) tilt 37→55°、upright .79→.57 后自行恢复（1.2 s 回 .987）；结束 (10.47,−8.53,z.46) cmd=0。关窗地址块已在 gui.log：保存地址 /home/robot/unified_fsm/logs/gui_20261221_221218.csv。
- **2026-12-21 晚（八）关窗后终端显示仿真 log 完整保存地址（默认 path；full 可选全量）**：用户"关闭mujoco窗口以后，终端显示仿真log保存地址（要全）"。`--console-log path`（默认）：关窗后打印 `===== 仿真 LOG 保存地址（完整路径）=====` + `逐拍 CSV（全量，N 行 x 37 列，bytes）: /home/robot/unified_fsm/logs/gui_*.csv`（绝对路径）+ 摘要（rows/states/pad_ticks/actions/end）+ `终端/事件 log 保存地址`（stdout 重定向文件，或控制台滚动输出）。`full`=地址+摘要+全部行×37列原样；`summary`=仅摘要；`none`=关；`--no-log` 不保存。实测默认 mode 856 行（`eval/p3_gui_close_path_log_sample.log/.csv`，地址+摘要、0 error）；full mode 909 行与 CSV 逐行一致（`eval/p3_gui_close_full_log_sample.*`）。测试 60 OK/0 FAIL。`run.sh` exec python → 终端运行 `./run.sh` 关窗即显示在该终端；后台 `> gui.log` 则在 `gui.log`（可 `tail -f`）。P3 GUI 已用新代码重启；GitHub `main` + tag `unified-fsm-console-log-path-20261221`。
- **2026-12-21 晚（七）用户真实手柄 session 分析（22:00–22:03）**：逐拍 CSV eval/p3_gui_user_gamepad_session_2200.csv（8247 行×37 列，真实 DualSense；全 spawn/v454/chase；只动摇杆无按键）：**实际爬上了 lab / long / wide**（zmax 1.02 / 1.77 / 1.22）；两次 PASSIVE（upright<0.53）都是开进地形：① long 楼梯下段近 −y 侧边（−3.94,−5.92,z.73）在下降中满舵+左横移（pad_wz→−0.79、pad_vy→−0.37）→侧翻；② 平地 (10.0,−6.7) 满 W 直行撞 y=−7.2 旧低障碍排 obs3 (10.2,−7.2)（z .46→.54 骑上后 tilt 0.9°→59°）；当时 router_up=1（v454 上梯路由切到 F160 直连，vx .60 不在其 0.30–0.45 训练域）。报告 docs/gamepad-session-20261221-2200-analysis.md；建议：楼梯上直行别满舵+横移/贴边、别直穿 y=−7.2 障碍排、可 L2 精细或 --fwd-max 0.45；可选
outer_up=1 时 vx 钳 0.45/up 分支忽略 vy,wz（待确认）。
- **2026-12-21 晚（六）GUI 逐拍日志（手柄+仿真 CSV）**：用户问"刚刚手柄操控的 log 有吗（手柄数据，仿真数据）"。如实：21:55 那次仅事件级 `gui.log`（3 次 v454 stick W → upright<0.53 PASSIVE → reset spawn；存 `eval/p3_gui_user_pad_attempts_2155.log`），无逐拍数据。新增 `TickLogger`：GUI 默认 `logs/gui_YYYYmmdd_HHMMSS.csv`（`--log-csv`/`--no-log`），50 Hz、37 列（手柄原始轴 ax_lx/ly/rx/l2、pad_vx/vy/wz、pad_actions、stick、src、pad_connected + 仿真 x/y/z/yaw/upright/tilt/vx/vy + 实际 cmd + state/model/lane/router_up/settle + 相机）；`telemetry` 增 `cmd`。虚拟手柄回归 `pad_sim_new.py`：1320 行/37 列，动作 △→F160、○→stand、Start→reset、□→v454、PS→相机、×→停杆、○→stand；x 0→1.79 m；0 error（样本 `eval/p3_gui_pad_sim_session_sample.csv`）。测试 **59 OK / 0 FAIL**（+`test_logging`）。P3 GUI PID 2554840 已带自动日志重启（`logs/gui_20261221_220028.csv`，真实 DualSense）；GitHub `main` + tag `unified-fsm-ticklog-20261221`。
- **2026-12-21 晚（五）GUI 视角**：默认 **跟随狗头 chase**（狗头在画面底部中央、镜头在狗后、方位角=狗头 yaw 平滑跟随；lookat=base+前向0.75+上0.42、dist3.2、elev−27°；投影实测 base(51%,80%) 轮(51%,95%) 头顶(51%,70%)）；**`c`/`C` 或手柄 `PS` 切换 chase ↔ free**（free=原 overview 鼠标拖拽/滚轮）；`--view chase|free`；仅 GUI 不影响控制。截图 `unified_fsm/eval/view_chase_spawn.png` / `view_chase_flat.png` / `view_chase_flat_after_turn.png`（XTest 实按 3+W+Q 转弯前后：相机随狗头转、狗头仍底部中央）。顺带修复 GUI 窗口大写字母键 `W/A/S/D/Q/E/G`（GLFW 传大写；现 lower 后交给 handle_key，XTest 实按验证）。测试 **57 OK / 0 FAIL**（+`test_camera`、PS=camera）。P3 GUI PID 2553818（chase/spawn/READY/v454）；GitHub `main` + tag `unified-fsm-chase-view-20261221`。
- **2026-12-21 晚（四）按 `AS2W-v454-F160-Unified-SIM_ONLY-r2.zip` 重新部署**：`unified_fsm/models/v454_r2/`（v454r2.onnx SHA `259d841f…c9ee`；manifest changed flat=0/down=0/up=256；同 v449 接口；**上楼梯=F160 直连**，取消旧 vx0.48 裁剪/镜像/转向/差动；平地/下坡=v449 不变）；**默认模型改为 v454**：`2`/□=v454（满W→vx0.60；零杆停车/保持；lab/wide/long/flightB/flightC 满W→松杆→8 站定全过）；`v`/△=F160 直连（0.45，保持不变）；`--model v449` legacy 对照（满W1.2 平地+旧石阶；无按键）；v454 旧石阶 30cm 会倾停（用 --model v449）；`--fwd-max 0.60`/`--f160-fwd-max 0.45`/`--policy-v454`。测试 56 OK/0 FAIL（+v454 flat/parity0/老地形/上梯5 lanes/legacy v449/CLI）。P3 同步+GUI 重启默认 v454；GitHub `main` + tag `unified-fsm-v454-r2-20261221`。
- **2026-12-21 晚（三）手柄不用 R3**：用户"新合一模型不要用 r3 切换，我手柄没有 r3" → 新增 `unified_fsm/gamepad.py`（BTN 无 r3/l3；**△/Y=F160、□/X=v449**、○=站定、×=松杆、Select=PASSIVE、Start=重置、L1/R1+D-pad←→=上一/下一 lane、L2=精细；R3/L3/R2 不用）；`unified_fsm.py` `handle_pad_action`/`cycle_lane`/`--no-gamepad`/`--gamepad-dev`/`--gamepad-debug`；GUI 自动识别手柄（P3 DualSense `[pad] connected ...`）；帮助/文档去掉 `v/R3`→`v/△`；测试 55 OK/0 FAIL（+`test_gamepad`：无 R3、△=F160、□=v449、轴/精细、pad 动作序列）。老 FSM legacy R3 映射未改（README 已注记）。GitHub `main` + tag `unified-fsm-pad-no-r3-20261221`。

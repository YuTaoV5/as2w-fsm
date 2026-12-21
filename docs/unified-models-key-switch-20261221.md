> **2026-12-21 晚二次更新（诊断后）**：本文下方"F160 实测 / 0.45 映射 / flightC 不支持 / FSM 默认物理档"等数值为**修复前**版本。后续发现并修复了 `_wheel_loads` 漏静态楼梯体的 bug、给 F160WALK 加 F160 物理合同档（5 ms implicitfast/elliptic/impratio10）、满 W 映射改 0.60；现：`test_unified_models.py` **24 OK / 0 FAIL**，F160 键 v+W(0.60)+8 可上 **lab/wide/long/flightB/flightC**，trot 恢复。完整根因/证据/新数值见 **`docs/f160-fsm-gap-analysis-20261221.md`**（现行）；本文保留为第一阶段记录。

# 移除场景自动逻辑；F160 作为第二个「合一模型」，按键切换（2026-12-21 晚，SIM_ONLY）

> 用户："严格不允许代码出现 approach 对正/居中 自动识别场景等等非本体可观测的东西放入状态机 … 看下上游仓库，将F160并入到合一模型中作为新的合一模型，然后当前直接做按键切换合一模型"
> 结论：**`as2w_fsm.py` 状态机里所有场景/几何感知逻辑已全部删除**（approach 对正/居中、楼梯/地形识别、自动接管、自动停顶、世界坐标门控）；改为**按键在「合一模型」间直接切换**：`2`/`□` = **v449 合一模型**（原默认），`v`/`R3` = **v453 F160 合一模型**（新）。两者都是摇杆驱动的单一模型；**无自动选模型/无场景判断**。F160 只支持前推直行/上楼；不能倒车/转向/横移/零杆停车（到顶按 `8`/O 站定或 `2` 切 v449）。**SIM_ONLY，未上真机**。

## 1. 上游仓库看到了什么

- 新分支 `origin/codex/cpro-remote-deploy`（commit `968a402`，"Archive CPRO 1216v3 five-policy remote FSM…"）：CPRO 1216v3「五合一」遥控状态机。`cpro/README.md`：原厂遥控 A=四足站立、START=FSALL16 平地、B=起身/滑行、Y=落地、X=急停；**策略 5 由 L1 持续按住触发 = v449 L28 m150 + DOWN6 m100**；`cpro/deploy/robots/as2w/common/as2w_publish.cpp` 注释称其为「策略5 楼梯/斜坡合一 (v449)」、`v449_controller.hpp` 称 v449 为 "unified walker, L28 + DOWN6 in-graph"；`cpro/models/v449/deploy.yaml` 342 obs / 16 act / memory 4。
- 即上游的「合一」= **一个模型承担一类行走（v449 把平地/楼梯/斜坡合在一个统一行走器里）**；「五合一」= 一个遥控状态机里并列多个可选控制器，由按键/遥控选择。该分支是 CPRO 离线归档，**本次未改 CPRO / 未上真机**。
- 本仓库仿真侧按同样原则：**不做任何场景识别/自动切换**；把「合一模型」做成**按键可选的两个模型**（v449 原样 + F160 新并入），直接按键切换；v449 仍是平地/转向/倒车/斜坡/楼梯的通用合一模型，F160 是新的上楼/直行合一模型（不假装它能替代 v449 的平地能力）。

## 2. 已从状态机删除的东西（严格审计）

`as2w_fsm.py` 删除：`_stair_info` / `_stair_context` / `_stair_assist`（approach 对正、居中、限速、steps 锁定、stair_locked）/ `_f160_stair_trigger`（自动 arm→刹车→FS→F160）/ `F160STAIR` 状态 / `F160_KINDS`、`F160_ENTRY_X`、`F160_FIRST_X`、`F160_TOP`、`F160_APPROACH_VX`、`F160_YAW_TOL`、`F160_LAT_TOL`、`F160_AUTO`、`STAIR_VX`、`STAIR_ALIGN` / `zero_latch`（顶后保持）/ `f160_arm` / `--no-stair-assist`、`--no-f160-auto`；`switch()` 进入 `FLATWALK` 的 `_reset_legs_to_stand()` 在 `FLATWALK↔F160WALK` 模型切换时跳过（不瞬移腿）。
保留的「自动」只有本体可观测保护：零杆→FS（v449 原有；F160 不启用）、翻转/站立前刹停（`stand_arm`，只用机身速度/姿态/角速度）、upright<0.53 倾倒→PASSIVE、F160 进入 30 拍零指令 settle（合同）；F160 航向保持只用**进入模型瞬间的 IMU yaw**（不读世界位置/场景/楼梯坐标）。
`tests/test_unified_models.py::test_static_audit` 用 tokenize 去掉注释/字符串后断言：上述禁止标识符全部不存在；`FSM` 类与 `F160Walk` 类内无 `base_pos` / `xpos` / `geom_xpos` / `geom_pos` / `qpos[:3]`。结果：**forbidden=[]、FSM_geo=[]、F160_geo=[]、F160_worldxy=False → OK**。
已删除/归档（`_workbench-temp/obsolete-tests-20261221/`）：`test_stair_assist.py`、`test_stairs_lane.py`、`test_entry_v447/448/449.py`、旧 `test_f160_stair.py`（自动接管 22 项）、`probe_f160_fsm.py`、`probe_f160_extra.py`、`diag_stair*`、`extra449.py`、`replay_log449.py`。旧 `eval/f160_stair_20261221/` 与 `docs/f160-stair-20261221.md` 保留为**已被取代的历史**（当日早先的 approach/自动接管实验）。

## 3. 新状态机（按键切换合一模型）

| 键 / 手柄 | 作用 |
|---|---|
| `2` / `□` | 切到 / 进入 **v449 合一模型**（`FLATWALK`；342 obs + memory 4；kp55/2 腿、轮 kd1；平地/转向/倒车/坡/楼梯；原始图 + 外置 heading assist 关闭，与之前默认一致） |
| `v` / `R3` | 切到 / 进入 **F160 合一模型**（`F160WALK`；v453 F160；342 obs / 16 act；kp55/2 腿、轮 kd2；前推直行/上楼；30 拍零指令 settle；机身 yaw 航向保持） |
| `8` / `O` / `○` | `FACTORY_STAND`（v449 行走中仍先刹停再站；F160 直接切 FS，实测在楼梯平台/边缘稳定） |
| `0` / `Select` | `PASSIVE`（阻尼） |
| `W/S/A/D/Q/E` | 摇杆量：v449 映射原能力（+1.2/−0.8、vy±0.4、wz±0.8）；**F160 只取 vx≥0**：0..1.2 → F160 vx 0..0.45（训练楼梯速度 0.30–0.45；满 W=0.45）；vy/wz 不送入 F160 |

- 直接切换：FS/FLATWALK→F160、F160→FLATWALK、行走中互切都允许（不再有「爬楼中忽略请求」）；v449→F160 行走中实测 up_min 1.00 稳定；F160→v449 零杆实测 hold（moved 0.07 m）。
- `--no-f160`：F160 模型关闭（`v`/R3 忽略；`[model] F160 合一模型 disabled`）；`--no-f160-heading-hold`：关闭 F160 的机身 yaw 航向保持（对照）。
- 无任何自动模型切换、无自动对正/居中、无自动停顶：**对齐/对位/停顶都靠用户**（先 v449 摆正/走到梯前 → 按 `v` → 按住 W；到顶按 `8`；或按 `2` 切回 v449 零杆停住）。
- `F160Walk` 仅用：`sim.angvel_b()/gravity_b()`（IMU）、`q16()/dq16()`（关节）、轮-世界接触法向力（摆腿限制）、stick、时间、进入瞬间 yaw；无世界坐标/场景读取。

## 4. 实测（P3；`eval/unified_models_20261221/`；`tests/test_unified_models.py` **21 OK / 0 FAIL**）

- golden 120 帧：obs/raw/applied/q_target/wheel_target 误差 **全 0**。
- **F160 键 v + W → 按 8 站定**（从对正静止/约 1 m 前起；无自动对正）：
  - lab x0=−0.3 yaw 0 / +10 / −10 → 3/3：end FS (2.31,−3.05,1.05)/(2.52,−2.75,1.03)/(2.37,−3.38,1.05)，up_min 0.88–0.90；
  - wide x0=1.2 yaw 0/+10 → 2/2：end FS (5.76,−10.03,1.25)/(5.94,−9.73,1.25)；
  - long x0=−5.5 yaw 0/+10 → 2/2：end FS (−1.28,−5.45,1.80)/(−1.08,−5.17,1.80)；
  - flightB x0=−10.65 yaw 0 → 1/1：end FS (−7.90,−1.58,0.69)，up_min 0.87；
  - **flightC 不作为支持项**：F160 对起点/姿态敏感（直接起点扫 −10.8/−10.5/−10.35/−10.2/−9.9 可上、−10.65/−10.0 掉；FSM 键控 x0 −10.35/−10.2 掉、−10.65/−10.5 未到顶）；v449 原始（无辅助）同样会掉（probe −10.35 vx=1.0 掉）。**无自动辅助后 flightC 不是可靠路径**（v449 在 verify_v441 的另一个起点/速度组合 zmax 0.75–0.78 可上 → 起点/速度敏感）。
- **F160 平地**（键 v）：W 3 s → dx +1.47 m、dy +0.01、up_min 1.00（实际约 0.5–0.6 m/s，指令只映射到 0.45）；**零杆 3 s → 仍前移 +1.28 m（约 0.47 m/s，不会停）**；反向 stick（−0.8）→ 被钳为 0，仍前移 +0.78 m（**不能倒车**）；wz=0.8 → 3 s 内 dyaw −2°（**不能转向**）；vy=0.4 → dy 0（**不能横移**）；均稳定（up_min 0.94–1.00）。
- **停顶/切换**：F160→`FACTORY_STAND` 在平台上 blend 0/1/3 实测全部稳定（up_min≥0.99、tilt≤6.8°；probe_handover），FSM 里按 8 全部 OK；F160→`2`（v449 零杆）站定 moved 0.07 m；v449(W)→`v` F160 行走中切换 up_min 1.00。
- **v449 原始（无任何辅助）**：W=1.2 → lab x0=−0.3 上（xmax 7.61, zmax 1.02, up_min 0.93）、wide（9.20, 1.26）、long（3.44, 1.80）、flightB（−0.72, 0.69）均爬上；**但 lab x0=0.55 W=1.2 会摔、x0=−1.0 W=1.2 会摔；verify_v441 原始行：lab 0.4 卡住 x=0.76、0.8 到 1.24 z=0.59、1.0 摔（GETUP）、1.2 到 10.96**；flightB/C 行由起点/速度决定（flightC 0.4/0.8/1.2 行 zmax 0.75–0.78 到顶）。即去掉自动辅助后 **v449 的楼梯行为是起点/速度敏感的**（这正是之前加辅助的原因）；楼梯请优先用 F160 键控，v449 用于平地/转向/对位/倒车。
- 回归：`test_flip_chain` **17 OK + 1 故意 PASSIVE**；`test_gamepad_unit`/`test_v398_unit` 通过；`verify_y22` 30 PASS/0 fail；`verify_v398`（诊断，45 行）正常跑完；`verify_v441` 原始行见上；AnyMotion smoke strict 2/2；P3 GUI 重启 0 error。

## 5. 未做 / 风险（如实）

- **SIM_ONLY**：未上真机、未改 CPRO/未上机；F160 `jam_brake` 未实现（训练有、交付评测无）；速度不跟踪（cmd 0.45 → 实际 ~0.5–0.6，轮饱和）；无原 13 门/双引擎/实机/ARM64。
- **F160 只做前向直行/上楼**：不能倒车/转向/横移/零杆停车；平地长距离、转向、下行、停启未验证；不是 v449 替代。
- **无自动辅助的代价**：没有 approach 对正/居中、没有楼梯识别、没有自动停顶；起点偏航大/偏出梯宽会掉（probe：lab ±10° 可、±20° 掉；flightB yaw±10° 掉；flightC 起点敏感）——需用户先用 v449 摆正/定位（body-observable 操作），再按 `v`；到顶按 `8`（时机靠人，约到顶后 0.1–0.2 s；按晚了几何上已到坡道也一般能站住）。
- F160→FS 在平台上稳；在斜坡中部/半阶上按 8 未验证；`flightC` 不保证；F160 起立/30 拍 settle 内零杆也会前移约 0.1–0.2 m；F160 零杆=前移不是停。
- P3 楼梯专家包仍存档未接入；旧 auto 证据保留为历史。

## 6. 文件 / 复跑

- 改：`as2w_fsm.py`（删除全部场景逻辑；`F160WALK` + `F160Walk`；`switch/shape/step/request` 调整；`2`/`v`/R3；`--no-f160`、`--no-f160-heading-hold`；移除 `--no-stair-assist`/`--no-f160-auto`）；`f160_stair.py`（策略实现不变）；`policies/f160_v453/PROVENANCE.md`；`README.md`、`eval/README.md`；`docs/world-wide-long-stairs-20261218.md`、`docs/f160-stair-20261221.md`、`eval/f160_stair_20261221/README.md`（历史注记）。
- 新：`tests/test_unified_models.py`（21 项 + 静态审计）；`docs/unified-models-key-switch-20261221.md`；`eval/unified_models_20261221/`（unified_model_test / probe_f160_manual / probe_handover / diag_f160_flightC / verify_v441_raw / verify_y22 / verify_v398_raw / flip_chain / P3 GUI）。
- 归档删除：`_workbench-temp/obsolete-tests-20261221/`（approach/自动接管相关旧测试与探针）。
```bash
cd /home/robot/as2w_fsm && export PATH=/home/robot/venvs/mujoco/bin:$PATH
python tests/test_unified_models.py
python tests/test_flip_chain.py
python tests/verify_v441.py
python tests/verify_y22.py
```
GUI：`./run.sh`；键盘 `2`=v449 合一模型、`v`=F160 合一模型（前推 W 直行/上楼，8 站定）；手柄 `□`=v449、`R3`=F160。

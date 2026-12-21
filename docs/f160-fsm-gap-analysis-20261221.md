# 为什么"纯 F160 很强、trot 有步态"，到 FSM 仿真里效果不好？——根因、证据与修复（2026-12-21 晚，SIM_ONLY）

> 用户观察："纯 f160 的上楼梯能力很强，trot 也有步态，为什么在 fsm 仿真里面效果不好"
> 结论：**不是 F160 能力问题，是我们 FSM 接入层的三个问题叠加**：
> 1. **我们的 bug（主因，已修）**：`F160Walk._wheel_loads` 只统计"轮 vs body 0（世界）"的接触力，而 FSM 世界的楼梯台阶/平台是**静态子体**（`stair_flights`、`wide_stair`、`long_stair`、lab steps 等，不在 body 0）→ 一上台阶轮载几乎全丢 → F160 的摆腿软限位判据（load<5 N → thigh≤1.20、calf≥−2.65）**对四条腿同时常开** → 对角 trot 变"四条腿一起被限"，步态退化、上硬梯（flightC/flightB）变差。
> 2. **物理/机器人合同不同（已用 F160 合同档缓解）**：F160 训练/评测是 5 ms + implicitfast + elliptic + impratio 10、affine PD、armature 0.01/frictionloss 0.5/0.15、27.512 kg、圆柱+STL 轮、base/legs μ0.35/solref0.02；FSM 默认是 1.25 ms Euler + pyramidal + impratio 1、软件 PD、armature 0/0.02、26.000 kg、仅 STL 轮、机器人全 μ1.0/solref0.007。**消融：只切 5ms/implicitfast/elliptic/impratio10 四项，FSM 里 F160 的"四轮同时失载"比例 ~0.78→~0.21（native 0.24–0.44），对角交替 trot 恢复；flightC 从难上变多起点可上**。
> 3. **几何 OOD + 手动协议**：FSM lab 宽 1.2 m（native 1.6）、riser 17/15/15/13 不等、平台仅 0.7 m（native 3.0）；flightB 6/12/18 + 0.15 m gap + 0.8 m 平台、flightC 8/16/24（24 cm > 训练最大 20 cm）+ gap + 0.8 m 平台；且没有自动对正/自动停顶——起点、偏航、按 8 的时刻全由人；满 W 原先只给 0.45（eval 扫速到 0.65）。
>
> 修复后（P3，`tests/test_unified_models.py` **24 OK / 0 FAIL**）：F160 键 `v` + W（满 W→F160 vx 0.60）+ 到顶按 `8`：
> **lab yaw 0/±10°、wide 0/+10°、long 0/+10°、flightB、flightC（x0 −10.2..−10.65 × 5.8–7.0 s 扫时全部落到平台）** 都能 FS 站定；trot 统计回到 native 量级；v449 原始行为不变；静态审计仍通过（无场景/自动逻辑）。**但**：long yaw−10° 仍弱；flightC 24 cm 属 OOD、按 8 时机敏感；无自动对正/停顶；F160 仍不能倒车/转向/横移/零杆停车；**只改了 `model.opt` 物理档（+load 计数/满 W 0.60），未改 FSM 机器人质量/碰撞/摩擦/增益**，不等于 native 全同构；**SIM_ONLY**。

## 1. 根因一：`_wheel_loads` 漏掉静态楼梯体（我们的接入 bug）

- old `F160Walk._wheel_loads`（与交付 `harness_mj.contact_scan` 同写法）只看 `b1==0 or b2==0` 的轮-世界接触；交付 harness 里所有台阶/平台都直接加在 `world` body 0，所以没问题。
- FSM 世界不是：lab / flightB / flightC / wide / long 的台阶与平台放在**静态子 body**里（如 `stair_flights`、`wide_stair`、`long_stair` 等）；轮-台阶接触的 `geom_bodyid` 是轮体 ↔ 静态子体，`body==0` 只在平地地面/部分地形出现。
- 后果：在台阶上 `loads≈0` → F160 摆腿限制 `loads<5` 命中全部 4 腿 → thigh≤1.20 / calf≥−2.65 的"软限制"一直压着所有腿（正常 trot 只在支撑相不限制、摆动相才限制）→ 对角步态退化成"四条腿同时限幅"。
- 证据（`diag_plant_fsm_before_loadfix.log` vs `diag_plant_fsm_after_loadfix.log`；swing = 该腿 load<5N 的帧占比；both = 前后对角"都至少有一条失载"即两组同时失载的帧占比；A/B = 仅一组失载的对角交替帧占比）：
  - FSM lab 修复前 `swing=[.73,.90,.55,.49] both=.72 A=.01 B=.20`；修复后 `[.44,.70,.39,.26] both=.39 A=.10 B=.39`
  - FSM G0（native 4×16×30）修复前 `[.50,.71,.42,.28] both=.44 A=.11 B=.38` → 修复后同；wide 修复前 `[.88,.95,.81,.79] both=.88` → 修复后 `[.55,.80,.41,.19] both=.56`
  - native harness：lab `[.43,.34,.22,.22] both=.24 A=.22 B=.20`；G0 `[.46,.32,.26,.22] both=.24 A=.24 B=.22`（即真 trot）
- 修复（`as2w_fsm.py` `F160Walk._wheel_loads`）：统计**轮体与任意非机器人 body**（world + 所有静态地形体；排除 base/legs/wheels 自身接触）的接触法向力；`_robot_bodies` = base_link,JT128,{FL,FR,RL,RR}_{hip,thigh,calf,foot}。与交付 `contact_scan` 的"轮-世界"语义一致（交付世界里台阶都是 world）。
- 修复后 golden 120 帧仍全 0 误差；静态审计 OK（`FSM`/`F160Walk` 仍无 `base_pos/xpos/geom_pos/qpos[:3]`）。

## 2. 根因二：FSM 物理/机器人 ≠ F160 评测 plant

`diag_f160_why.py models`（P3，同一 venv）：

| 项 | native F160 harness (`sim/robot.xml`) | FSM world |
|---|---|---|
| timestep / integrator / cone / impratio | **5 ms / implicitfast / elliptic / 10** | 1.25 ms / Euler / pyramidal / 1 |
| 机器人总质量 | **27.512 kg**（base 12.092） | 26.000 kg（base 10.58；JT128 0） |
| armature 腿 / 轮 | 0.01 / 0.01 | 0 / 0.02 |
| frictionloss 腿 / 轮 | 0.5 / 0.15 | 0 / 0 |
| 驱动 | affine PD（kp55/kd2 腿、轮 kp0/kd2） | motor+软件 PD（同 kp/kd，SPEED_K 截断） |
| 轮碰撞 | 圆柱 r0.086 + STL mesh 碰撞 | 仅 STL mesh 碰撞 |
| base/legs μ、solref | 0.35、0.02 | 1.0、0.007 |
| 脚轮 μ、solref | 1.0、0.007 | 1.0、0.007 |
| 地面 μ | 1.0（台阶同） | 0.62（台阶 1.0） |
| robot-robot | 轮-轮可碰（脚 contype1/conaff1） | 轮-轮不碰（4/3）；轮-腿可碰 |

**2×2 隔离实验（同一 F160 协议：settle 30、vx、机身 yaw heading hold、start=first−1.0 m、yaw 0；`diag_plant_native_on_all_geos.log` + `diag_plant_fsm_*.log`）**：

| 几何 | native plant（harness） | FSM plant（默认） |
|---|---|---|
| G0 native base（4×16/30, w1.6, 平台3.0） | TOP 3.4–3.6 s（up_min .89, tilt 27） | **TOP 4.06–4.12 s**（up_min .89） |
| G1 lab（17/15/15/13, w1.2, 平台0.7） | TOP 3.44–3.54 s（up_min .88） | **TOP 4.04–4.10 s**（up_min .88–.89） |
| G2 wide（5×16, tread .70, w2.0, 平台0.8） | TOP 8.06–8.12 s（up_min .91） | **TOP 8.50–8.64 s**（up_min .92） |
| G3 long（9×15/30, w1.6, 平台0.8） | TOP 5.32–5.62 s（up_min .90） | **TOP 5.86–6.04 s**（up_min .90） |
| G4 flightB（6/12/18, gap .15, 平台0.8） | vx .45 TOP 3.7 s；vx .32 掉 3.4 s | 可爬过（up_min .85，xmax −5.07..−5.53）但 0.3 s 四轮顶窗未满足 |
| G5 flightC（8/16/24, gap .15, 平台0.8） | **vx .32/.45 TOP 3.84–4.34 s**（up_min .83, tilt 34） | vx .32 可爬过（end −6.38, up_min .83）无顶窗；vx .45 掉/卡（xmax −8.4） |

→ **标准/宽/长梯在 FSM plant 也能上**；差距主要在 **flightB/flightC 这类"非均匀 + gap + 0.8 m 短平台 + 24 cm"硬梯**与 **trot 质量**。几何上 native 3.0 m 平台、宽 1.6、均匀 16 cm，FSM 1.2 m 窄/不等高/0.7 m 平台 + flight 8/16/24，本身就是 OOD 组合，手动还无自动对正/停顶。

**消融（`diag_loadfix_ablation.log`，flightC x0=−10.35，load 修复后）**：在 FSM 默认基础上逐项加：

| 变体 | 加的项 | end x / z | up_min | swing both | diag A/B |
|---|---|---|---|---|---|
| fsm | — | −8.44 / 0.60 | .92 | .68 | .09/.17 |
| **opts** | **仅 5 ms implicitfast elliptic impratio10** | **−7.88 / 0.73（上到平台）** | .92 | **.29** | **.21/.15** |
| inertia | + armature .01/frictionloss .5,.15 | −8.04 / .72 | .91 | .26 | .25/.19 |
| geom | + base/legs μ.35 solref.02 | −8.04 / .72 | .91 | .26 | .25/.19 |
| mass | + base +1.512 kg | −8.23 / .66 | .92 | .17 | .41/.12 |
| masks | + 轮-轮接触 | 同 mass | .92 | .17 | .41/.12 |
| all | 全部 | −8.23 / .66 | .92 | .17 | .41/.12 |

→ **积分/接触选项（5 ms implicitfast elliptic impratio10）是步态差异的主因**；其余项影响小。`diag_plant_variants_lab10_flightC.log`：opts 下 lab yaw+10 的 both .33、A .23/B .11（native-like），但 yaw+10 横向漂到 y≈−2.34（靠近 1.2 m 梯右边）→ 满 W=0.45 时 8 站定会踩边掉；满 W=0.60 + 合适时刻（4.3–4.7 s）时 lab ±10 全部稳（见 §4）。

## 3. 修复内容（本次代码）

1. **`F160Walk._wheel_loads`**：统计轮 vs 非机器人 body（world+静态地形）法向力（§1）。
2. **F160 物理合同档**：`FSM.F160_PLANT = {dt:0.005, integrator:3(implicitfast), cone:1(elliptic), impratio:10.0}`；进入 `F160WALK` 时 `_set_plant` 调用 `sim.set_timestep(0.005)` + 设 `model.opt`，`sim.step()` 自动 4 子步；离开到任何其它状态恢复 `FSM_PLANT={0.00125,0,0,1.0}`。**只切 model.opt，不改质量/碰撞/摩擦/增益/机器人**；`--f160-plant {native,fsm}`（默认 native；fsm = 强制 F160 也用 FSM 1.25ms Euler 对照）。属模型物理合同，不读任何场景/位置；静态审计仍过。
3. **满 W 映射 0.45→0.60**：`F160Walk.FWD_VX=0.60`，stick vx∈[0,1.2]→F160 vx∈[0,0.60]。0.60 在交付评测扫速 0.30–0.65 内，但高于训练楼梯采样 0.30–0.45（属手动操作外推；未改 policy/gain/wrapper/合同；不声称训练合同变更）。实测 0.60 让 flightC、lab ±10° 更稳。
4. 其余不变：无场景/自动逻辑；`2`=v449、`v`=F160；`8` 站定、`0` 被动；`--no-f160`、`--no-f160-heading-hold`。

## 4. 修复后实测（P3，`eval/unified_models_20261221/`）

- `tests/test_unified_models.py`：**24 OK / 0 FAIL**（golden 0；静态审计 OK；plant profile 进入/恢复断言 OK）。
- **F160 键 v + W（满 W→0.60）→ 到顶按 8**：
  - lab yaw 0/+10/−10（x0 −0.3，drive 4.5 s）→ 3/3 FS：2.37/−2.94/1.04、2.32/−2.61/1.04、2.33/−3.30/1.04；up_min .87–.90，up_end 1.00（扫时 4.3–4.7 s 全 OK；4.2 s 在 ±10 会太早掉）。
  - wide yaw 0/+10（8.9 s）→ 2/2：5.76/−9.90/1.25、5.77/−9.66/1.25；up_min .89–.92（扫时 8.6–9.2 全 OK；8.4 太早掉）。
  - long yaw 0/+10（6.4 / 6.3 s）→ 2/2：−1.30/−5.29/1.80、−1.32/−4.65/1.80；up_min .89–.90（扫时 6.0–6.6 全 OK；6.0 对 yaw0 会太早掉；**yaw−10 仍弱**：6.2–6.6 只停台阶/晃（up_min .24–.81），不保证）。
  - flightB（x0 −10.65，7.2 s）→ FS −8.12/−1.80/0.67，up_min .94，up_end 1.00（扫时 7.0–7.4 OK；6.8 太早掉）。
  - **flightC**：x0 −10.5 d6.6 → FS −7.87/−6.01/0.76 up_min .93；x0 −10.35 d6.2 → FS −8.25/−6.00/0.70 up_min .92；扫时 **4 个起点（−10.65/−10.5/−10.35/−10.2）× 7 个时刻（5.8–7.0 s）全部 FS 落到平台**（up_min .89–.93，up_end .91–1.00；见 `probe_native060_timing_sweep.log`）→ flightC 由"不支持"变为"**需 timng 的可用项**"（按 8 约 5.8–7.0 s，按早/按晚都可能掉）。
- **平地（F160，native 档，0.60）**：W 3 s → dx +1.54 m、dy .02、up_min 1.00；零杆 3 s → 仍 +1.30 m（~0.47 m/s，不停）；反向 stick → 钳 0、仍 +0.76 m、晃动 up_min .69 但不倒；wz .8 → dyaw −0.7°；vy .4 → dy .01；均稳。
- **切换**：F160 顶→`2`（v449 零杆）holds moved 0.07 m；v449(W)→`v` F160 行走中 up_min 1.00；F160→`8` FS 在平台稳；plant 进入/恢复断言 OK。
- **v449 原始（无辅助）**：lab x0−0.3 xmax 7.61 zmax 1.02、wide 9.20/1.26、long 3.44/1.80、flightB −0.72/0.69、up_min .92–.98（不变；`--f160-plant` 只影响 F160WALK）。
- **回归**：flip chain 17 OK+1 故意 PASSIVE；gamepad/v398 unit 通过；verify_y22 30 PASS/0 fail；AnyMotion smoke strict 2/2（本次未改这些路径；最终 GUI 见 `p3_gui_f160.log`）。

## 5. 现在还剩什么（如实）

- **long yaw−10° 仍弱**；lab ±20°、flightB yaw±10° 未验证/此前 0.45 档失败；flightC 是 OOD（24 cm）+ 时机敏感，按 8 需 ~5.8–7.0 s。
- 手动协议不变：无自动对正/居中/停顶；`v` 前先对正/定位；F160 不能倒车/转向/横移/零杆停车（零杆前移 ~0.47 m/s，停按 `8` 或 `2`）。
- **物理仍非 native 全同构**：只切了 model.opt 四项；质量 26.0 vs 27.512、轮仅 STL vs 圆柱+mesh、armature/frictionloss/μ/solref 未改。因此不声称 F160 native 132 门等价；若要把 tro t/硬梯再拉近，需按 F160 合同补轮圆柱碰撞/质量/armature/frictionloss/机器人 μ/solref，或直接在 F160 native 场景评测。
- `jam_brake` 未实现；速度不跟踪（cmd 0.60→实际 ~0.5–0.7、轮饱和 ~75–90%）；SIM_ONLY；未上真机/CPRO。

## 6. 复跑

```bash
cd /home/robot/as2w_fsm && export PATH=/home/robot/venvs/mujoco/bin:$PATH
python tests/test_unified_models.py          # 24 OK / 0 FAIL
python diag_f160_why.py models               # model diff table
python diag_f160_why.py native               # native plant on G0..G5
python diag_f160_why.py fsm                  # FSM plant on G0..G5 (needs flat/_tmp_g0_scene.xml; writes it)
python diag_f160_ablate.py                   # flightC sweep + plant ablation + key-v 0.60
python probe_native060_sweep.py              # full timing sweep (native profile + 0.60)
```
（诊断脚本在 P3 `/home/robot/` 与 `/home/robot/as2w_fsm/`；本地 `_workbench-temp/` 保留同名副本；日志在本目录。）

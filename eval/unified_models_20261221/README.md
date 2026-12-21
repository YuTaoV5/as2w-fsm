# eval/unified_models_20261221/ — 无场景自动逻辑 + 按键切换「合一模型」证据（2026-12-21 晚）

方案/结论/风险：`docs/unified-models-key-switch-20261221.md`；实现：`as2w_fsm.py`（`F160Walk`，`2`=v449 合一模型 / `v`=F160 合一模型）；策略合同：`policies/f160_v453/`。
**与被取代的 `eval/f160_stair_20261221/` 不同：本目录对应已删除全部 approach 对正/居中/自动识别/自动接管/自动停顶的版本。**

| 文件 | 内容 |
|---|---|
| `unified_model_test.log` | `tests/test_unified_models.py`：**21 OK / 0 FAIL**（golden 120 帧误差 0；静态审计 forbidden/geo 全空；F160 键 v+W→8 停顶 lab 3/3、wide 2/2、long 2/2、flightB 1/1；F160→v449、v449→F160；F160 平地前向/零杆前移/无倒车转向横移；v449 原始楼梯 lab/wide/long/flightB；`--no-f160`） |
| `probe_f160_manual.log` | F160 直驱 FSM 世界（无 FSM 状态）：平地零杆/前向/倒车/横移/转向；梯段 vx 扫（lab/wide/long/flightB/flightC）；到顶零杆仍前移；yaw 偏置（lab ±10 可、±20 掉；wide/long ±10 可） |
| `probe_handover.log` | v449 原始（无辅助）楼梯；v449 零杆刹停；F160→FS 在顶（blend 0/1/3 均稳）；F160→v449 零杆；v449→F160 行走中 |
| `diag_f160_flightC.log` | F160 flightC 起点敏感：直接 −10.8/−10.5/−10.35/−10.2/−9.9 可上，−10.65/−10.0 掉；pre-FS 25 步 3/3 可上；FSM 键控 −10.35/−10.2 掉、−10.65/−10.5 7.2 s 未到顶 → **flightC 不作为可靠支持项** |
| `fsm_verify_v441_raw.log` | 默认（无辅助）`verify_v441`：flat 行不变；lab 原始 0.4 卡住 0.76 / 0.8 到 1.24 z0.59 / 1.0 摔 GETUP / 1.2 到 10.96；flightB/C 原始行 |
| `fsm_verify_y22.log` | `verify_y22`：30 PASS / 0 fail（y22/y21 自带图内模式，非场景状态机） |
| `fsm_verify_v398_raw.log` | `verify_v398` 诊断（无 PASS/FAIL 汇总）：flat/阶梯/石阶原始行 |
| `fsm_flip_chain.log` | `test_flip_chain.py`：17 OK + 1 故意 PASSIVE |
| `p3_gui_f160.log` | P3 GUI 最终日志（scene flat/as2w_scene.xml；2=合一模型v449 / v=合一模型F160；`[f160] ... enabled=True`；0 error） |

**SIM_ONLY**；无自动对正/居中/识别/停顶；F160 只能前推直行/上楼（零杆前移 ~0.47 m/s、无倒车/转向/横移）；flightC 不稳定；`jam_brake` 未实现；速度不跟踪；未上真机。


## 2026-12-21 晚二次更新（根因诊断/修复；现行）
`docs/f160-fsm-gap-analysis-20261221.md` 的原始日志：

| 文件 | 内容 |
|---|---|
| `unified_model_test.log` | **24 OK / 0 FAIL**（现行；修复后：F160 lab 0/±10、wide 0/+10、long 0/+10、flightB、flightC 2/2；plant profile 进入/恢复；flat 前向/零杆/反向/转向/横移；v449 原始；--no-f160） |
| `diag_plant_native_on_all_geos.log` | native F160 harness plant 在 G0..G5（FSM 几何）：lab/wide/long/flightC TOP；flightB vx.45 TOP/.32 掉；trot 统计 |
| `diag_plant_fsm_before_loadfix.log` / `diag_plant_fsm_after_loadfix.log` | FSM 默认 plant：修复前（台阶 load≈0，both .44–1.0、A≈0）/修复后（both 降、交替恢复；G0/lab/wide/long TOP；flightB/C 可爬过但 0.3 s 四轮顶窗未满足） |
| `diag_loadfix_ablation.log` | flightC 起点/vx 扫 + plant 消融（opts/inertia/geom/mass/masks/all）：**仅 5ms implicitfast/elliptic/impratio10** → both .68→.29、A/B .21/.15、end −7.88 上平台；其他项影响小 |
| `diag_plant_variants_lab10_flightC.log` | lab yaw+10 与 flightC 的 plant 变体矩阵：opts 下 trot native-like，但 0.45 时 lab yaw+10 横漂到边；all 更差 |
| `diag_fwd060_fsm_vs_native_plant.log` | 满 W=0.60：fsm plant vs native plant 的 lab/wide/long/flightB/flightC 扫时（native 档+0.60 最稳） |
| `probe_native060_timing_sweep.log` | **现行 timing**：lab 0/±10（4.3–4.7 s）、wide 0/+10（8.6–9.2）、long 0/+10（6.0–6.6；yaw−10 弱）、flightB（7.0–7.4）、flightC 4 起点 × 5.8–7.0 s 全 FS 落平台 |
| `probe_profile_timing_pre060.log` | 中间实验（native 档但 W=0.45、0.60 前）：lab yaw+10 按 8 在 4.4–4.9 会踩边掉 → 促成 FWD 0.60；flightC 0.45 需更晚按；保留作对照 |
| `diag_f160_flightC_pre_loadfix.log` | 修复前 flightC 起点敏感（旧诊断；已被 `diag_loadfix_ablation.log` 取代） |
| `probe_f160_manual.log` | 修复后（默认 FSM plant、0.45 档）手动平/梯探针（旧映射；现行见 `probe_native060_timing_sweep.log`） |

旧 `diag_f160_flightC.log`（修复前）已重命名/清理；`unified_model_test.log` 为现行 24 OK/0 FAIL。

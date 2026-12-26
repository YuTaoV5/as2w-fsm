# 新 FSM：W3.2-long 权重接入（默认 w3L_2000；j/k 切换）— 2026-12-25

用户指示："新fsm里面基础权重换成这个，支持按键切换模型"。来源：W3.2-long 两个交付包（`w3L_2000`、`w3L_3500`；P3 源 `/home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/w3_delivery_20261225/`；本地副本 `_workbench-temp/w3_delivery_20261225/`）。

## 接入内容

- 模型（`unified_fsm/models/`）：
  - `w3l_2000/policy.onnx` SHA256 `2a3d1023148b4a3053ad43f117733d8d05897317d4afddb4612c745e4e0414d7`；`model_2000.pt` `c90db600…`；README/manifest/export/config 一并放入。
  - `w3l_3500/policy.onnx` SHA256 `bc5edeed2a522e9fb5eb7cbdd619f5a3344a593f1fccfad09ee3ea9627696431`；`model_3500.pt` `0075be5d…`；README/manifest/export/config 一并放入。
- **契约**：W3.2-long 与 W2 相同（W2 合同 v1）：obs **342 = 6×57 history（newest first）**、actions 16、无 memory；frame 57 = `[gyro*0.25, grav, cmd*[2,2,0.25], dof_err(16), dq*0.05, last_action]`；`leg = default + 0.25*clip(a[:12],±100)`，`wheel_vel=10*clip(a[12:],±100)`；策略 50 Hz / 物理 200 Hz（4 substeps）；腿 kp55/kd2、轮 kp0/kd2；history 初始复制首帧、last_action 初始 0。已核对 `w3_env.py`（W3Env 继承 `w2_3_env.MixedEnvV3`）与 FSM `W2Pilot`/`OwnObserver` 逐项一致 → 直接复用 `W2Pilot`，只换 ONNX 与 SHA 校验（`W3L_2000_SHA` / `W3L_3500_SHA`）。
- **默认**：`DEFAULT_MODEL = "w3l_2000"`（均衡首选）。`./run.sh` 不带 `--model` = w3L_2000；`W` 从 READY 起步用当前模型；`--script "FLATWALK:…"` 用当前模型。
- **按键切换**（键盘）：**`j` = w3L_2000，`k` = w3L_3500**；可在 READY / 行走中切换（F160WALK ↔ W3 直通；`2`/□ 回 v454、`b`=ctrl_200、`m`=c2_50、`n`=soup75、`v`/△=F160）。**手柄无空闲键**：W3 切换用键盘 j/k 或 `--model w3l_2000|w3l_3500`（手柄原有 □/△/○/×/Select/L1/R1 不变）。
- CLI：`--model choices` 增加 `w3l_2000`,`w3l_3500`；新增 `--w3-fwd-max`（默认 **0.70**）、`--policy-w3l-2000`、`--policy-w3l-3500`。
- **W3 指令包线映射**（避免把 W3 当 W2 的 1.2 开）：W3.2 训练 flat 包线 vx ±0.70、vy ±0.40、wz ±0.90；FSM 对 W3：`full W (1.2) → +0.70`、`full S (-0.8) → -0.70`、A/D → vy ±0.40、Q/E → wz ±0.90；零转向时保持 heading hold（±clip）；`z` 慢速 ×0.5 → 0.35。**上楼梯请按 z 慢速（0.35）**（W3 训练 up cmd 0.30–0.65；实测 lab 满 W 0.70 会失稳/摔倒，慢速 0.35 可上平台到 FS）。
- `[default]` / `[w3]` / `[keys]` / `[model]` banner 更新；`telemetry` 加 `w3_fwd_max`；`W2Pilot` 注释/类说明扩展为 W2/W3 共用。
- 旧 `as2w_fsm` 未动（仍 base S8；W3 仅接新 FSM）。S8 fast 起身不变；默认权重改变不影响 `u`/8/自动起身与默认 ctrl_200 之间的键（b 仍可切 ctrl_200）。

## 验证（P3，2026-12-25 09:2x）

- **88 OK / 0 FAIL**（`eval/test_unified_fsm.log`；+2 W3 报告行 & 默认行更新）：
  - `DEFAULT_MODEL=w3l_2000`、fresh `UnifiedFSM` model=w3l_2000、CLI 不带 `--model` `FLATWALK:3.0` full W → FS model=w3l_2000, x=+6.51。
  - W3 key switch round-trip：`j→w3l_2000, k→w3l_3500, j→w3l_2000, b→ctrl_200, k→w3l_3500, 2→v454, j→w3l_2000`；`j` 从 v454 → F160WALK w3l_2000。
  - CLI flat full W 3 s → FS：w3l_2000 x+6.51；w3l_3500 x+6.49（vx≈0.56 m/s）。
  - 原有 ctrl_200/c2_50/soup75/v454/F160 测试、S8 fast READY/PASSIVE/自动 27 组/自然两摔/CLI、static audit 全部仍通过（88 OK）。
- **基础地形探测**（`eval/w3_20261225_probes.log`；非完整评估，仅烟测）：
  - `w3l_2000 lab --slow`（0.35）8 s → 上到平台 F160WALK z .946，upright .981，随后 FACTORY_STAND z .930，通过。
  - `w3l_2000 lab` 满 W（0.70）8 s → 未上完，t=8.0 guard→GETUP，t=9.5 PASSIVE（up −.94，S8 STOP/滚背）；**lab 请用 z 慢速或 `--w3-fwd-max 0.6` 级**。
  - `w3l_2000 wide` 满 W 4 s → F160WALK z .733 → FS z .775 up 1.0。
  - `w3l_3500 stones` 满 W 4 s → F160WALK z .612 → FS z .653 up 1.0。
- P3 GUI 已以默认 W3 重启：`--lane lab`（无 `--model`）→ **PID 1610438**；banner `[default] --model 默认 = w3L_2000`；log `logs/gui_20261225_092722.csv`；0 error。
- 交付包自带评估（原样，详见 `eval/w3_delivery_20261225/`）：
  - **w3L_2000（均衡首选）**：flat 179/210（0 fall）、A108 105、B108 103、slope 167/0/41、stairs 12、gait 10；旧门 formal 失败 strict,gait；四腿 9/10 未达；probe weighted .2350；current critic lane_min .722；60/60 完整。
  - **w3L_3500（A108/B/探针最强备选）**：A108 107、B108 106、probe .2254、flat 179、stairs 12；代价 gait 8、long 23、strict 7、slope 160、**outside 16（速度覆盖外，非空间越界）**、current critic rough_stones .271；四腿 9/10。
  - 两包均为 **checkpoint-only 交付候选，非最终验收、不自动晋级**（final 仍 W3.4 w3a_10000）；**SIM_ONLY，未真机/DDS/LowCmd/部署验证**；无 seed 筛选/门限放宽；`rich/` 与 30MB vendor 不在包内。

## 边界/提醒

- **不要**把 W3 当 W2 的 1.2 速度包线：FSM 已按 W3 flat 包线 ±0.70/±0.40/±0.90 映射；上梯用 `z`（0.35）或 `--w3-fwd-max` 降低，满 W 上 lab 会摔（实测）。
- W3 包自带评估未过最终门（formal strict/gait；四腿 9/10；3500 还有 long/strict/slope/outside、current rough_stones .271）；FSM 只验证了 flat / wide / stones / lab-slow 烟测与键位/切换；**不是真机放行依据，SIM_ONLY**。
- W3 交付时间 2026-12-25 09:20–09:22（训练当时 ~iter 3730；3750 后续点未纳入）；若用 3750/4000/最终 6000 再出增量包，按同规格替换 ONNX+SHA 即可。
- 键位：`j`/`k` 为新增；旧 `2`/□、`v`/△、`b`、`m`、`n`、`u`、`8/O`、`0` 不变；手柄无 W3 按钮。
- 详证：`eval/w3_delivery_20261225/`（TOP_README/MANIFEST/两模型 README/STAGE evidence/汇总/gates/flat/stairs/slope）；`unified_fsm/models/w3l_*/README.md`（模型卡）。


## 增量：加入 `w3L_4000`（部署交付候选，2026-12-25 下午）

来源：P3 `/home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/w3_deploy_delivery_20261225/`（`deliver_w3L_4000_deploy_20261225.zip` SHA `a4b1ba135169dd3cbc556af5448d4348be2cef49a2ffff086e99b8e7193c24e5`，155 文件；`w3L_4000_deploy/weights/policy.onnx` SHA `fa9a9491d35f3f309edf9784f542fa6dd35d2f9d42031657838e668311453b0c`；`model_4000.pt` `d74ef95585648dec0ff3b820f23365f421c052aca0ad1f380342ddfed0df582c`）。
- 包内 `DEPLOYMENT.md` / `OBS_ACTION_SPEC.md`：**同 W2/W3 342/16 合同**（6×57、leg .25、wheel 10、clip100、50Hz/200Hz、kp55/kd2、轮 kp0/kv2、力矩±15 N·m）；**r05/4000 轮目标再钳制 ±12 rad/s**。本 FSM `W2Pilot` 一直 `wheel_ctrlrange=12.0` + `ctrllimited=True`（未采用被弃置的 wheel-free r2），与 4000 合同一致；flat 满 W 实测 wheel ctrl 峰值 8.70 ≤12。
- 接入：`models/w3l_4000/`（policy.onnx、model_4000.pt、manifest、export.json、config_4000.json、training_contract_r05.json、README/DEPLOYMENT/OBS_ACTION_SPEC）；`eval/w3l_4000_deploy/`（交付 zip + 文档 + eval 摘要）；`W3L_4000_POLICY/SHA`；`W2Pilot` 复用；`--model w3l_4000` / `--policy-w3l-4000`；键盘 **`l` = w3L_4000**；**手柄 `D-pad ↑` 三档循环：2000→3500→4000→2000**（其它模型→2000）。默认仍 `w3l_2000`。
- 验证：综合测试 **89 OK / 2 FAIL**（2 仍为已知 F160 楼梯；W3L_4000 的 `l` 键往返、`--model w3l_4000` CLI flat 满 W 3 s→FS x+6.49、D-pad↑ 三档循环均通过）。`eval/w3l_4000_deploy/probes_20261225.log`：flat 满 W wheel ctrllimited=True max |ctrl| 8.70 x6.40 up_min .997；wide 满 W→FS z .775；stones 满 W→FS z .668（tilt 11.6° up .980）；lab `--slow`→F160WALK z .978→FS z .964 up .976。P3 GUI 默认 W3 重启 PID 1835868（log `gui_20261225_124649.csv`；banner 含 `[w3] w3L_4000`；0 error）。
- **4000 已知短板（包内明示，必须随性能读）**：旧门 formal 未过（strict 7/9、gait 11/12、long 23/24；continue strict 7<8）；四腿 0/10；fwd0.8 0/6；下楼梯 8/12/16 级 24/24 摔；stones current-critic .358；A108 side3/outside16；B99（fall2/side7）；B99 等。旧门其它：flat 179、A108 105、slope 165、probe 180/480。**SIM_ONLY / 非最终验收 / 不可真机**；延迟 40–80 ms 未覆盖；4500 不如 4000；回退 `fallback_w3a_200`。

## 增量：W3N_7000（`w3l_7000`，r07 低速楼梯，NO-CLAMP）+ 界面 HUD

详见 `w3l-7000-hud-20261225.md`。要点：7000 为 `w3_r07/ckpt/w3N_7000`（ONNX `e0a94a81…` / model `3ebd15f1…`）；`i` / `--model w3l_7000` / D-pad↑ 第4档；轮合同 **NO-CLAMP**（`ctrllimited=False, ctrlrange=±1000`），2000/3500/4000 仍 ±12；`_set_wheel_limit` 按模型切换并在 reset 恢复。r07（基于 6000 的专项）7000 低速上台阶 A108/B 108/108、stairs 12、lab/long 30/30、slope 171，但旧门 strict6/gait6 未过、下台阶 8/12/16 全摔、四腿0/10、flat177 → 非候选；4000 仍部署包。HUD：MuJoCo `Handle.set_texts` 左上大字显示当前 `MODEL`、右上 STATE/LANE、左下切换提示、右下遥测；切换实时更新（实拍 `eval/w3l_7000/hud_live_20261225_lab.png`）。

## 增量：A500（`r09a_500` = r09A `w3Q_500`）

详见 `r09a-500-20261226.md`。A500 是 r09A Stage A 恢复权重（no-clamp）；键盘 `p` / `--model r09a_500` / 手柄 D-pad↑ 第5档（2000→3500→4000→7000→A500→2000）。NO-CLAMP（`ctrllimited=False ±1000`）与 7000 同，2000/3500/4000 仍 ±12；默认仍 `w3l_2000`。HOLD=[]；A108/B 108/108、flat179、stairs12；旧门 formal 未过 strict6/gait7、four_leg1/10、down_08/12/16 24/24 摔、current min .344；Stage A 硬项未全达、Stage B 门禁未过 → 研究非候选；4000 部署包不变。

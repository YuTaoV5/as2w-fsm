# W3N_7000（w3_r07 arm w3N，it7000）— 低速楼梯专精 / NO-CLAMP 轮合同

> **研究权重、非部署候选、SIM_ONLY、不可真机**。4000 部署包不变（7000 不能替代 4000）。来源：`w3_r07/ckpt/w3N_7000`（P3 `/home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/`）。
> FSM 键名 `w3l_7000`；**键盘 `i`** / `--model w3l_7000` / **手柄 D-pad ↑ 第4档**（2000→3500→4000→7000→2000）。默认仍 `w3l_2000`。

## 文件与 SHA

- `policy.onnx` SHA **`e0a94a81c9540cf2943172ad3b81b391bfbbb1c693ea676aa0fec2ac0293a54a`**（1067035 B；export parity max|diff| 3.22e-06）
- `model_7000.pt` SHA **`3ebd15f16ea8bf465901a3ab7111b6e81b7048fc5a933a9c2bf6fd5773784a77`**（2311989 B）
- `manifest` / `export.json` 与源一致；完整评估见 `../../eval/w3l_7000/`（`W3N_7000_CAPABILITY.md`、`STAGE_7000_EVIDENCE.md`、`w3_contract_r07.json`、`oldgate_w3N_7000.json`）。

## 合同（必须匹配）

- **W3.2 342/16**，观测/动作包装与 r05 W3L 4000 相同：6×57、cmd×[2,2,0.25]、leg 0.25、wheel 10、clip ±100、leg_action_alpha=1.0、wheel_velocity_observation=zero、wheel_gain_baked（`min(1,(sum|scaled_cmd|+7|scaled_wz|)/0.20)`）、50Hz 策略 / 200Hz 物理、腿 kp55/kd2、轮 kp0/kv2.0、力矩 ±15 N·m。
- **唯一关键差异：轮目标 NO-CLAMP**。r07 合同 `clamp.removed=true, wheel_ctrlrange=1000, world_ctrllimited=false`（训练 world SHA `7b609ff6…`；不是 r05 的 ±12）。`w3_no_clamp.py`：无额外 12 rad/s 钳制，只有动作 clip ±100 → 轮目标 `10*a` 上限 ±1000。
- 本 FSM **按模型** 设轮限幅（`_set_wheel_limit`）：`w3l_7000` → `ctrllimited=False, ctrlrange=±1000`；`w3l_2000/3500/4000`（r05 ±12）与全部 legacy/F160 → `ctrllimited=True, ctrlrange=±12`；切换模型/`reset_lane` 时正确恢复；`test_w3_models` 中有往返检查。
- **不要**把 7000 当作 ±12 的 4000 直接对比；也不要把 7000 的 no-clamp 环境结果与 ±12 口径混用。

## 能力与短板（来自 `eval/w3l_7000/W3N_7000_CAPABILITY.md`）

- **强项**：A108 **108/108**、B108 **108/108**（10/20 级 16cm 台阶 0.32/0.45/0.60 全过）；旧门 stairs10/20 12/12；lab/long 30/30；wide/stones/zero 12/12；slope 171；cone 171/192；平地 0.30–0.70 全过（后退 18/18；右转 18/18；左移/右移 .30 可）；上台阶探针 top 119/192（历史最佳）；Q2 对角/切换回 4000。
- **短板**：**旧门 formal 未过** strict 6<9、gait 6<15（r07 目标 gait≥11、strict≥7 也未达）；下台阶 8/12/16cm **24/24 摔**（仅 ≤6cm 可下）；倒坡 2、iso_rev 0；fwd0.8 **0/12**（实际最高约 0.55 m/s）；左转 .20/.30 **0/12**；右移 .20 0/6；四足配合 **0/10**；zero/axes_stop/knee_x fail；flat **177**（<4000 179）；current value rough .623 / flat .6795（<.7）；探针 .2084（弱于 6000，强于 4000）。
- **定位**：低速上台阶/上坡专精；**研究、非候选**；4000 仍是部署包；7500/8000 继续观察（不自动晋级）。

## FSM 烟测（本机，SIM_ONLY）

- flat 满 W 3 s → FS：x 6.355（W3 命令 0.70），`ctrllimited=False`、ctrlrange ±1000、`max|wheel ctrl|` 8.573、up 1.00；切 `j`→2000 恢复 ctrllimited=True ±12，切 `i`→7000 再回 False ±1000。
- lab `--slow`（0.35）8 s → F160WALK z .959（up .978）→ FS z .941 up .975（与 4000 相近）。
- wide 满 W 4 s → FS z .777 up 1.000；stones 满 W 4 s → FS z .655 up 1.000 tilt 0.25°。
- 上梯仍按 `z` 慢速（0.35，落在 r07 低速训练 0.28–0.36 附近）；满 W 上 lab 不保证。

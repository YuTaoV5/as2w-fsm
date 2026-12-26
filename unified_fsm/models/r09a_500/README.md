# A500（r09A_500 = w3Q_500）— r09A Stage A 恢复权重 / NO-CLAMP 轮合同

> **研究权重、非候选、SIM_ONLY、不可真机**；4000 部署包不变；r09 的 last_good 记录是 `w3Q_500`（无 HOLD），但 **Stage A 目标未达 / Stage B 门禁未过**，不自动晋级。来源：`w3_r09/ckpt/w3Q_500`（P3 `/home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/`）。
> FSM 键名 **`r09a_500`**；**键盘 `p`** / `--model r09a_500` / **手柄 D-pad ↑ 第5档**（2000→3500→4000→7000→A500→2000）。默认仍 `w3l_2000`。

## 文件与 SHA

- `policy.onnx` SHA **`ae525a6fbf2cbbcf1f36dffde12c66d00bee8684bbd2c677b81cc887247df51e`**（1067035 B；parity 3.22e-06）
- `model_500.pt` SHA **`50e0c227324b23ff320aca3d7b26eb755b4b589f9d93b1f046ec78bce0783904`**（2311953 B）
- `manifest` / `export.json` 与源一致；证据 `eval/r09a_500/`（`STAGE_500_EVIDENCE.md`、`R09A_500_AUDIT.md`、`R09A_FINAL_HANDOVER.md`、`w3_contract_r09.json`、`oldgate_w3Q_500.json`、`r09_stageA_status.json`、`current_critic_ev_500.json` 等）。

## 合同（必须匹配）

- **W3.2 342/16**，包装与 r05/r07 W3 相同：6×57、cmd×[2,2,0.25]、leg 0.25、wheel 10、clip ±100、leg_action_alpha=1.0、wheel_velocity_observation=zero、wheel_gain_baked、50Hz/200Hz、腿 kp55/kd2、轮 kp0/kv2、力矩 ±15 N·m。
- **轮目标 NO-CLAMP**：r09 合同 `world.wheel_ctrlrange=1000.0, wheel_clamp_removed=true`，world SHA `7b609ff6…`（r07/r09 同）；只有动作 clip ±100 → 轮目标 `10*a` 上限 ±1000，无 12 rad/s 钳制。
- FSM 按模型隔离：`w3l_7000` 与 `r09a_500` → `ctrllimited=False, ctrlrange=±1000`；`w3l_2000/3500/4000` 与 legacy/F160 → `ctrllimited=True, ctrlrange=±12`；`_set_wheel_limit` 切换/reset 时正确恢复（测试验证 2000/3500/4000/7000/A500 往返）。
- 训练线 r09A：init `w3N_7500`、anchor 4000 掩码、LANE_W_R09A、LSS+Q2+R09（Q3/Q4 off）；这些均为 training-only；eval W32 不变。

## 评估结果（r09A Stage A 唯一官方 eval = w3Q_500；HOLD=[]；Stage A 目标未达）

- **强项/达标**：**A108 108/108**（.32 n10 12/12、n20 24/24；timeout 0/stall 0）；**B 108/108**；**flat 179**（0 fall）；**stairs 12/12**；lab/long 24/24；wide/zero 12/12；slope fwd **173**、iso 47；cone 173；down_06 0 摔。
- **未过/短板**：旧门 **未过 formal** strict **6**、gait **7**；four_leg **1/10**；probe up 47/192（.2368）；down_08/12/16 **24/24 摔**、down_fwd 0/6；slope rev **2/192**；probe rough 1/48；current lane_min **.34395**（rough_stones）；stones 11/12；down-special h.08 0%；Stage A 硬项过 9/未过 7；**Stage B 门禁 NOT passed**。
- **结论**：A500 无 HOLD、A108/B/flat/stairs 强，但 gait/strict/四腿/下台阶/倒坡未达 → **研究记录、非候选、不晋级**；r09 基线仍 w3N_7500；4000 `aa132ac1…` 部署包不变。

## FSM 烟测（本机，SIM_ONLY）

- flat 满 W 3 s → FS：x **6.356**、up 1.0、`ctrllimited=False ±1000`、max |wheel ctrl| 8.607；切 `j`→2000 恢复 True ±12；切 `p`→A500 回 False ±1000；切 `i`→7000 仍 False；切 `j`→2000 True。
- lab `--slow` 8 s → F160WALK z .933（up .979）→ FS z .916 up .976。
- wide 满 W 4 s → FS z .777 up 1.0；stones 满 W 4 s → FS z .655 up 1.0（tilt .18°）。
- 上梯仍建议 `z` 慢速（0.35）；满 W 上 lab 不保证。

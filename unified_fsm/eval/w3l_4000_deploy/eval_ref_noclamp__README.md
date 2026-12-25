# 参考评估（r06 去钳制环境；w3L_4000_ref）

- 目的：给出 4000 权重在**去掉轮 12 rad/s 钳制**的新环境下的行为参考；**不是部署合同口径**（4000 训练/主评估为 ±12）。
- 结果：A108 105（fall0/side3/outside16）、flat 179（0 fall）、B 99（fall2/side7）、slope 165/2/44、probe 179/480、weighted .2392（flat0/up .395/down .80/slope .2418/rough0）、oldgate strict7/gait11/lab24/long23/wide12/stones12/zero12/cone165/stairs12/rc4 4/rc_climb6；60/60 完整。
- 初始 critic（w3L_4000 on no-clamp）：warm .98253 / lane_min .35796（rough_stones）/ flat .71453 / full .95874；`initial_critic_warm_gate=false`（仅 rough_stones），continuation waiver A 已记录（`initial_critic/WARM_GATE_RULING.json`）；w3b 仅 referee。
- 基线：`baseline/c2_50_baseline.json`（no-clamp weighted flat0/up .400/down .80/slope .3084/rough0/overall .2571；2× flat0/up .8000/down1.0/slope .6168/rough .2084/overall .5142；slope 重标定非放宽；legacy 列在 md）；`STAGE_R06_BASELINE_EVIDENCE.md`。
- 文件：`oldgate/`、`reports/`、`probe/`、`initial_critic/`、`baseline/`、`run_manifest.json`。

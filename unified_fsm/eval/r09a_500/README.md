# A500 (r09A_500 = w3Q_500) — 接入与证据索引

- 模型：`models/r09a_500/{policy.onnx, model_500.pt, manifest, export.json}`；ONNX `ae525a6f…`、model `50e0c227…`。
- 选择：键盘 `p` / `--model r09a_500` / 手柄 D-pad↑ 第5档；默认仍 `w3l_2000`；no-clamp（`ctrllimited=False ±1000`），与 7000 同；2000/3500/4000 仍 ±12。
- 文件：`STAGE_500_EVIDENCE.md`、`R09A_500_AUDIT.md`、`R09A_FINAL_HANDOVER.md`、`R09_500_WEIGHT_VERIFY.md`、`W3_R09_PLAN.md`、`w3_contract_r09.json`、`contract_amendment_1.json`、`oldgate_w3Q_500.*`、`r09_stageA_status.json`、`current_critic_ev_500.json`、`w3_summary.json`、`w3_final_acceptance.json`、`w3_trends.md`、`guard_500.json`、`probes_20261226.log`、`test_unified_fsm_91_ok_2_fail.log`。
- 结果：HOLD=[]；A108 108/108、B 108/108、flat 179、stairs 12；旧门 formal 未过 strict6/gait7；four_leg 1/10；down_08/12/16 24/24 摔；Stage A 目标未达、Stage B 门禁未过；**研究权重、非候选、SIM_ONLY、不可真机**；4000 部署包不变。
- 测试：91 OK/2 FAIL（2 已知 F160 楼梯）；A500 键/CLI/D-pad 五档/轮限幅/HUD 全覆盖。

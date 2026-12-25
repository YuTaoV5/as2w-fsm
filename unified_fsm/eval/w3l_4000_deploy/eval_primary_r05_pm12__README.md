# 主评估（r05 ±12 轮合同口径；部署对应口径）

- 评估时间 2026-12-25 10:10:32（`w3_eval_r05/eval_one.sh 4000`）；wall 554 s。
- 参数：4096×21 长跑 r05 的 4000 点；oldgate（B 方案 + W1 legacy ±12）、480 W3.2 探针（20 lane×24）、A108/flat210/B/slope/60 组四腿、current-weight critic EV（`current_critic_ev_4000.json`）、w3_summary。
- 结论：**无 HOLD**（60/60/240/120 缺 0/0；flat 0 fall；无 2×；two_bad=false）；checkpoint-only；warnings：formal strict/gait/long；continue strict 7<8；四腿 0/10；current lane_min .358（rough_stones）。
- 关键数：flat 179（0 fall）；A108 105（10 36/36、20 69/72；fall0/side3/outside16）；B 99（fall2/side7）；slope 165/2/44；oldgate strict7/gait11/lab24/long23/wide12/stones12/zero12/cone165/stairs12/rc4 4/rc_climb6；probe 180/480、weighted .2405；current EV warm .98253/min .35796（rough_stones）/flat .71395/full .95976/full_flat .33153；initial critic（w3b）warm .97790/lane_min .81017/full .93167/full_flat .17938。
- 文件：`STAGE_4000_EVIDENCE.md`、`oldgate/`、`reports/`、`probe/`、`current_critic_ev_4000.json`、`w3_ev.json`、`w3_summary.json`、`w3_process_monitor.json`、`w3_final_acceptance.json`、`w3_trends.md`、`run_manifest.json`、`guards/`（guard_4000、harvest_4000）、`initial_critic/`（w3b 参考）。
- 历史口径：本目录是 ±12 口径；与 `../eval_ref_noclamp/`（去钳制参考）及 r06 结果不可混用。

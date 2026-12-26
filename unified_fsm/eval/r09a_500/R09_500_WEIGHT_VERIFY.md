# r09A 500 权重/自然完成核验（2026-12-26 03:05；只读 guard）

- **自然完成 03:05:07**：`PPO_DONE arm=w3Q rc=0` + `=== W3.2-R09A COMPLETE arm=w3Q` + `DONE ../ckpt/w3Q`；PPO/queue 已退；无 FATAL；TB 6014 保留。
- **权重 2/2**：[250,500]；250 weight-only（无 250 eval）；500 待 eval（仅 w3Q_500 官方 eval；eval-harness 03:06:18 启动 eval_one.sh 500 PID 2060295 / run_w3 PID 2060306）。
  - 250 model `ed2e2008…`/ONNX `18030206…`/config `b51e9ada…`/export `1af3f84c…`；train_log 250 it1..250；末 EV .96343/ret 9.450/soup_mse 9.85e-5/fall .1591。
  - **500 model `50e0c227324b23ff320aca3d7b26eb755b4b589f9d93b1f046ec78bce0783904` / ONNX `ae525a6fbf2cbbcf1f36dffde12c66d00bee8684bbd2c677b81cc887247df51e`**/config `616727bb…`/export `ecd7d0bf…`；train_log len **500** it **1..500**；末 EV **.96288**/ret 9.512/reward .12208/soup_mse **1.069e-4**/fall .2196/done 214。
- **guard**：`--stage 500` **PASS 179/0 fail/1 warn**（warn=TB 6008 远程未监听；预期）；`guard_500.json` **`34a03399…`**；`all_saved_complete=true` [250,500]；无越界权重（无 750/1000/1250）；无 250 eval run（runs 仅 refs）；自然完成语义 PPO_DONE/COMPLETE/DONE/无 FATAL 全核；config 全核（4096/500/start0/stages 250,500/save 250/workers16/torch6/no-guard/parent=7500/anchor=4000 masked/LANE_W_R09A/W32_R09A no downhill/Q3/Q4 off/LSS+Q2+R09/imports/estimator=7500=4000/actor-critic/std .01/无覆盖）。
- **训练信号**：250 last50 soup .000100 → 500 末 1.069e-4；fall 250 .159 → 500 .220；ret 9.45→9.51；EV .963→.963；down_fall 250 末 .487；up_fall 250 末 .116；slope .212；rough 0（500 末逐项待 train_log 统计）。
- **下一步**：eval 500 完成 → STAGE_500/SHA → 二次审计（60 sentinel-aware/HOLD/2×/two_bad prior 7500 好/waiver A `8062fe76…`/current EV/oldgate/probe flat48/down-special T=800 h.08≥50%+h.06 100%/downhill 10-15 record/Q2 修正/A108 .32 硬门 n10≥10/12/Q3-Q4 off/amendment targets/Stage B gate）；**Stage B 不自动签**；4000 不变；r08/r07/r06/r05/250 只读。

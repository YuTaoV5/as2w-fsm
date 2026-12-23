# W2.2-A 教师与合同复审（SIM_ONLY）

- 日期：2026-12-23
- 范围：保留 K1012 m20；新增 K1012 m120、V456 A42P m3120 交叉评估；统一 plant/world；native vs unified contract；lab/long/wide/stones/flightB/flightC/10级/20级/第二仿真器。
- 状态：**W2.2-A 完成**；W2.1 仍为未完成、原验收标准不降；soup75 是 W2.2 研究父点；fc_top/BC0 保留对照。
- 配置：`w2_2/configs/w2_2_a_config.json`；原始结果：`w2_2/reports/w2_2_a_teacher_cross_eval_unified.csv`（288 行，`contract_mode` 区分 native/unified）。复跑命令见本报告末尾。

## 1. 教师与选拔证据

| 教师 | 来源/权重 | ONNX SHA256 | 原生合同要点 |
|---|---|---|---|
| K1012 m20 | v455k_f160_s601 model_20.pt | `3e6d16789e5c1db1ec199e937511600beba0acffd8901b200cdf8c01fd681263` | raw cmd [1,1,1]；leg .25 / wheel 10；ONNX 内烘焙 leg alpha .6、轮上限 0.7558（0.65 m/s）；部署软限位 (1.20,-2.65,0,0)；jam_brake=0；cmd-blind 18/342 |
| K1012 m120 | `w2pick01/W2_UP_K120_SIM_ONLY`（v455k500_s601 model_120.pt，PT 131e66c7…） | `b82585670cb6a33ea575550f4268789aaa0675b3fd0f87fcdbf6f5f404c4e017` | 同 m20，加：ONNX 内 EMA .6（不重复过滤）、接触负载<5 N 摆腿限位、限位后回填历史；jam_brake=0 |
| V456 A42P m3120 | `w2pick01/new3120`（v456a42p_cont_s601 model_3120.pt） | `6911c4b52b2742eaeaa8d3988f7ba1712f7d58b9ea0aa5ffdc21836effc9680e` | alpha .6/轮上限 0.65，**无摆腿软限位**（README：3120 无此限位）；10/20 级选拔专长 |

- 选拔证据（`w2pick01`）：phys.py A/B 8 场景×6 起点：K120 top 92/fall 0/contact 19；WE40 88/2/16；A42P续3120 90/0/50；F160 71/3/34。README 明确 K120/WE40/F160 用接触负载<5 N 摆腿限位、3120 无此限位。
- 统一合同（unified，学生侧）：cmd_scale (2,2,.25)、leg .25、wheel 10、leg alpha 1.0、无 cap、无软限位；教师 ONNX 内已烘焙的 alpha .6/轮 cap 不二次施加。

## 2. 合同与执行审计（native vs unified）

- 观察/动作/历史：342（6×57，最新帧在前）；reset 复制首帧填满、last_action=0；`OwnObserver`；动作 ±100 裁剪后再映射/限位。
- 增益（plant，所有合同相同）：腿 kp55/kd2.0；轮 kp0/kd2.0；hip/thigh 60 N、calf 90 N、foot 15 N、wheel ±15 N；wheel ctrlrange ±12 rad/s。
- 执行动作运行统计（288 次运行的 action_stats，累计）：

| 合同 | 教师 | max|a| | 软限位 thigh 命中 | 软限位 calf 命中 | clip100 | 轮 cap | 历史回填 | NaN |
|---|---|---:|---:|---:|---:|---:|---|---|
| native | k1012_m20 | 6.56 | 6240 | 1577 | 0 | 0.650 m/s | 全 ok | 0 |
| native | k1012_m120 | 8.01 | 6604 | 2184 | 0 | 0.650 m/s | 全 ok | 0 |
| native | v456_a42p_m3120 | 12.69 | 0 | 0 | 0 | 0.650 m/s | 全 ok | 0 |
| unified | k1012_m20 | 9.76 | 0 | 0 | 0 | 0.650 m/s | 全 ok | 0 |
| unified | k1012_m120 | 14.29 | 0 | 0 | 0 | 0.650 m/s | 全 ok | 0 |
| unified | v456_a42p_m3120 | 10.73 | 0 | 0 | 0 | 0.650 m/s | 全 ok | 0 |

- **软限位确实生效且被回填**：native m20/m120 命中软限位；`backfill_ok=True`（`ExpertPilot.commit` 将限位后的 `a` 写入 `last_action`）；unified 合同无软限位。轮 cap 由 ONNX 烘焙，0.65 m/s（0.7558×10×0.086）。
- 接触判定：`contact_scan_all_terrain`（静态台阶体，非 body 0）；swing/stance 用轮负载<5 N 分类（软限位）；与原生 F160 FSM 一致。
- 地形几何：`world_f160`（lab 17/15/15/13+平台+3 m 坡；wide 5×.16/踏面 .70；long 9×.15/踏面 .30；flightB 6/12/18+gap；flightC 8/16/24+gap；stones 10/20/30 cm）；10/20 级用 `H.scene_stairs_up(.16,.30,n=10/20,width 1.6,mu 1.0)`（顶 1.6 m/3.2 m）。
- 第二仿真器：W1 `eval_vx11/multicap_eval_mj.py`（W1 场景；stairs_up N=9、踏面 .295、级高 .20 → 顶 **1.8 m**；W1 flat 合同，无 F160 软限位）。

## 3. W2 统一 plant 交叉评估结果（6 扰动种子；stones 用 ok_yz）

| 场景 | m20 native | m20 unified | m120 native | m120 unified | m3120 native | m3120 unified |
|---|---:|---:|---:|---:|---:|---:|
| lab | **6/6** | **6/6** | **6/6** | **6/6** | 0/6 | 0/6 |
| long | **6/6** | **6/6** | 5/6 | 0/6 | 0/6 | 0/6 |
| wide | **6/6** | **6/6** | **6/6** | 1/6 | 0/6 | 0/6 |
| stones | **6/6** | **6/6** | **6/6** | 3/6 | 0/6 | 0/6 |
| flightB | 1/6 | 5/6 | 4/6 | 1/6 | 0/6 | 0/6 |
| flightC | 5/6 | 5/6 | 5/6 | 3/6 | 0/6 | 0/6 |
| 10 级 | **6/6** | **6/6** | **6/6** | **6/6** | **6/6** | **6/6** |
| 20 级 | **6/6** | **6/6** | **6/6** | **6/6** | 5/6 | 5/6 |

- 第二仿真器（W1 `multicap_eval_mj --suite quick`）：三名教师完全一致：flat_fwd 2/2、flat_vy_p04 0/2、flat_wz_p05 0/2、rough_fwd 2/2、obst_fwd 2/2、**stairs_fwd 0/2、down_fwd 0/2**、rc_climb 4/4。
- 关键观察：
  1. **m3120 是 10/20 级专长，不是 W2 F160 世界 drop-in**：10/20 级 6/6、5/6；但 lab/long/wide/stones/flightB/C 在 vx .45 全部 0/6（其原生无软限位 + 训练/选拔域是 10/20 几何）。
  2. **m120 在 flightB 优于 m20**（native 4/6 vs 1/6），但 long 5/6；m120 的 native 软限位/EMA 对长楼梯是必要的（unified 去掉软限位后 long 0/6、wide 1/6）。
  3. **合同差异显著**：m20 native flightB 1/6 vs unified 5/6；m120 native long 5/6 vs unified 0/6、wide 6/6 vs 1/6。cmd_scale 与软限位会改变通过率，**不能把合同差异当成教师能力**。
  4. 1.8 m 第二仿真器 stairs/down 三名教师均 0/2：超出 W2 long（1.35 m）/教师训练域，教师侧缺口。

## 4. 四类原因分类

1. **教师本身不会**：m20 flightB 1/6；m3120 的 W2 F160 车道 0/6（域外）；1.8 m 第二仿真器三名教师 stairs/down 0/2。
2. **学生蒸馏失败**：W2.1 soup75 flightC 0–1/6，而 m20/m120 教师 flightC 5/6 → flightC 是学生侧失败（教师可）；soup75 flightB 1/6 与 m20 教师 1/6 同低（教师/学生双限）；m120 flightB 4/6 说明换教师可提升 flightB（但 long 5/6）。
3. **仿真合同差异**：m20/m120 native 软限位 vs unified 无软限位（flightB/long/wide 通过率显著变化）；m3120 无软限位在 F160 世界 0/6、在 10/20 几何 6/6；第二仿真器用 W1 flat 合同、1.8 m 几何 → 0/2。
4. **评估协议错误**（已修正，不再作为结论）：stones 的 `x_min=None` 导致原 `success` 恒 False（改用 ok_yz）；wide 6.1 s 过短（9.0 s）；drive/stop/settle、接触扫描、25° 倾角阈值、历史回填等 W2.1 早期 artifact。

## 5. 结论

- **当前 W2 统一教师仍是 K1012 m20（native）**：lab/long/wide/stones/10/20 级 6/6，flightB 1/6、flightC 5/6、第二仿真器 1.8 m stairs/down 0/2。
- K1012 m120 是 flightB 的改进候选（4/6），但 long 5/6；V456 A42P m3120 是 10/20 级专长，不能直接替换 F160 世界教师。
- flightB、1.8 m 是**教师侧能力缺口**；flightC 是**学生蒸馏失败**；合同差异可放大/掩盖能力差异，必须在 W2.2-B/C 中固定 native 合同提供标签、统一合同用于学生。
- 下一步：W2.2-B（soup75 父点、冻结 actor/estimator、真实 W2 平地+楼梯混合环境 Critic 预训练，1024 并行）；W2.2-C 约束 PPO 短筛。

## 6. 复跑命令

```bash
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python w2_2/tools/w2_2_teacher_eval.py all
cd /home/robot/as2w-evalmj-20261209/him
for pair in "k1012_m20:/home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/k1012_m20/export/policy.onnx" \
            "k1012_m120:/home/robot/AS2W-Agent-1218/rl/w2pick01/W2_UP_K120_SIM_ONLY/policy.onnx" \
            "v456_a42p_m3120:/home/robot/AS2W-Agent-1218/rl/w2pick01/new3120/policy.onnx"; do
  name=${pair%%:*}; onnx=${pair#*:}
  /home/robot/IsaacLab/.venv/bin/python /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/eval_vx11/mj/multicap_eval_mj.py --onnx "$onnx" --suite quick --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/w2_2/checks/second_sim_${name}.json
done
```

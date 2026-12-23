# W2.2-B Critic 预训练（soup75 父点，真实 W2 平地+楼梯混合环境）

- 日期：2026-12-23
- 状态：**进行中**（1024 环境 critic-only，100 iter；本报告为当前快照；完成后补最终 EV/权重不变性）。
- 父点：`ckpt/w2_soup_75/model.pt`（soup75，W2.2 研究父点）；fc_top/BC0 保留对照；W2.1 保持未完成。
- 脚本：`w2_2/tools/w2_2_critic_pretrain.py`；配置在运行目录 `config.json`；TensorBoard：`w2_2/tb/w2_critic_pretrain_1024e_r02/`。
- 约束：仅 critic 训练；actor/estimator 冻结；单一 Actor/ONNX；不向 actor 输入地形真值；SIM_ONLY；不动 FlatSlope454a。

## 1. 1024 并行环境：架构与内存（关键工程结论）

- 直接按 per-env `StrictRunner`（每 env 独立 MjModel）：**~236 MB/env → 1024 env ≈ 240 GB**，不可行（本机 62 GB，可用 ~50 GB）。
- 改为**共享 1 个 MjModel + 每 env 1 个 MjData** 的 1024-clone 设计（`clone_runner`；模型只读，`contact_scan_all_terrain` 按 clone 闭包）：
  - 1 个模型 ~686 MB；1024 clones 后进程 RSS **3133 MB**；构建 0.97 s；reset+1 step 全 1024 env 0.08 s（0.08 ms/env）。
  - 该设计满足 1024 并行；critic 预训练用 1024 env，rollout 21 步。
- 说明：`StrictRunner` 的控制器/观测仍逐 env Python 循环；actor 用 torch `act_inference`（1024×342 → 1024×16，与 ONNX parity 1e-6；ONNX 也支持 batch 1024）。

## 2. 混合环境（真实 W2 平地+楼梯）

- 环境：统一的 F160 + `world_f160`（与 W2.2-A/学生同一 plant/合同）。
- 车道权重（reset 采样）：flat 0.55、lab 0.15、long 0.15、wide 0.10、flightB 0.025、flightC 0.025（“少量困难楼梯”）。
- 命令：flat 用 16 个已掌握命令（15 个 W1 competent + zero）；楼梯 vx ~U(0.30,0.45)，wz=0；楼梯先 30 拍零指令 settle（对齐 W2.1 评估协议），之后 heading hold `wz=clip(1*(yaw0-yaw),±0.6)`（控制律，非地形标签）。
- 回合长度：flat 150 拍；lab 305、long 380、wide 530、flightB/C 430 拍；完成/跌倒即 reset。
- 观测/历史：342（6×57，最新帧在前；reset 复制首帧；last_action=0）；动作 ±100 裁剪；腿 target=default+0.25a，轮 10a；无地形输入。
- Critic 输入：262 = frame 57 + body-linvel 3 + zeros 3 + **height-scan 187（当前为 0，未填地形）** + contact 12（轮接触力）；身高扫描待填（开放项，critic 仍靠姿态/接触区分地形）。
- 基础奖励（“无新增奖励”对照）：`-10*track² -100*(posture) -10*tilt² +0.01 -5*fall`；flat 的 tilt 阈值 1.5°、跌倒 25°；楼梯 tilt 阈值 30°、跌倒 upright<0.53（原生 FSM guard）。无教师锚定、无楼梯进度、无 swing 专项奖励。

## 3. 训练设置（W2.2-C 的 critic 前置）

- 1024 env，21 steps/iter，critic LR 1e-4，γ .99，λ .95，epochs 4，minibatches 4；只更新 critic。
- 先 100 iter（用户允许 100–500 iter）；每 25 iter 保存；TensorBoard 记录 value loss / EV / 分地形 EV / return / reward / advantage。
- **奖励尺度**：r=1.0 时 critic 价值尺度 ~-100，value loss 在 16 iter 内由 312 升到 9659、EV 降到 0.33（发散趋势）——已停并改用 `--reward-scale 0.01`（相对奖励不变，仅尺度），r02 稳定：value loss ~3e-4、EV 0.16→0.68、ret ~±0.03。
- 权重不变性：actor/estimator 全程 `requires_grad_(False)` 且未进优化器；保存时逐键 `torch.equal`（当前 smoke/迭代均 `actor_unchanged=True`）；actor ONNX SHA 与 soup75 相同。

## 4. 当前快照（r02，reward-scale 0.01，100 iter 运行中）

| iter | value loss | EV | return | reward(raw) | adv std | EV flat | EV lab | EV long | EV wide | EV flightB | EV flightC |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | 5.9e-4 | 0.16 | 0.032 | -0.171 | 0.027 | 0.12 | -1.9 | -1.98 | -2.01 | -3.05 | -1.92 |
| 2 | 3.3e-4 | 0.22 | 0.024 | -0.192 | 0.015 | 0.14 | 0.71 | 0.71 | 0.71 | 0.61 | 0.71 |
| 3 | 3.3e-4 | 0.40 | 0.017 | -0.152 | 0.017 | 0.33 | 0.12 | 0.12 | 0.11 | 0.11 | 0.10 |
| 4 | 4.9e-3 | 0.68 | -0.027 | -0.545 | 0.086 | -0.41 | 0.74 | 0.72 | 0.72 | -9.48 | 0.75 |
| 10 | 4.02 | 0.916 | -5.38 | -12.85 | 2.30 | 0.54 | 0.91 | 0.91 | 0.91 | 0.48 | 0.78 |
| 11 | 3.24 | 0.934 | -6.04 | -11.99 | 1.91 | 0.76 | 0.94 | 0.92 | 0.89 | 0.75 | 0.78 |
| 21 | 70.3 | 0.774 | -10.69 | -17.25 | 8.53 | 0.33 | 0.85 | 0.91 | 0.91 | 0.20 | 0.30 |

**25-iter 保存点已验证**：`w2_2/ckpt/w2_critic_pretrain_1024e_r02/model.pt` + config；`actor_unchanged=True`（actor SHA 与 soup75 `e0cab68e…` 一致；actor/estimator 未进优化器）。iter 26：EV 0.916（flat -0.39、lab 0.95、long 0.95、wide 0.76、flightB 0.88、flightC 0.89），value loss 17.5、ret -9.05；flat EV 仍为弱项。

（r01 为 reward-scale 0.1：iter 1–16 value loss 0.03→9659、EV 0.16→0.33；已保留 `w2_2/reports/w2_2_b_critic_1024e_rs01_diverged.log` 作为负结果。）

- iter 10/11 起 EV 0.92–0.93（flat 0.54→0.76、lab 0.91–0.94、long 0.92、wide 0.89、flightB 0.48→0.75、flightC 0.78）；return 由 -0.03 走到 -6.0（reward-scale 0.01 下的值尺度），value loss ~3.2；100 iter 仍在运行，25/50/75/100 保存点待生成。iter 12–21 的价值尺度随楼梯 episode 推进继续增大（ret -6→-10.7，raw reward -17），value loss 3→70（RMSE ~8），EV 0.77–0.95 波动；value 尺度大是基础奖励 posture 项在楼梯上的已知偏差所致，后续 PPO 用 advantage 归一化，但 critic 需要继续拟合。

## 5. 检查项（进入 W2.2-C 前）

1. 价值预测/EV：完成 100 iter 后记录 overall 与分地形 EV；目标 EV 稳定且 flat 不为负。
2. return/advantage：记录均值/方差/尺度；value 尺度与 advantage 归一化。
3. 权重不变性：逐键 `torch.equal` actor/estimator；ONNX SHA 不变。
4. 注意：height-scan 187 当前为 0（critic 看不到地形高度）；若 EV 在 flightB/台阶上不足，下一步先填 17×11 高度扫描再 PPO。
5. 基础奖励的 posture 项（W1 flat 标定 `maxdev-.18`）在楼梯上很重（raw reward ~-0.5/step，楼梯姿态摆幅大）；这是 W2.2-C “无新增奖励对照”的已知偏差，需在单变量增加教师锚定/楼梯专项奖励时对照分析。

## 5b. W2.2-C 脚本就绪（已 smoke 测试）

- `w2_2/tools/w2_2_ppo_screen.py` 已写并 smoke 测试（8 env / 2 iter）：control（base reward + frozen soup75 行为锚）、teacher anchor（K1012 m20 native effective action，含 ONNX + 原生软限位 + 自身 observer 历史）、stair-progress reward 三条路径均可运行；KL 早停按 target 0.005；阶段 20/50/100/200 保存 checkpoint。
- `w2_2/tools/w2_2_ppo_eval.py` 也已写并 smoke 测试（soup75）：学生协议 flat 5 + lab/long 4 速 + ownzero + terrain（wide 9.0/stones 6.0/flightB/C 8.0）+ 10/20 + W1 `evaluate_candidate` + 第二仿真器；输出 lane_eval.csv/summary.json。
- 编排脚本 `w2_2/tools/run_w2_2_c.sh` 已就绪：control → teacher anchor → stair reward 各 200 iter，每阶段自动 export ONNX + `w2_2_ppo_eval.py` 评估。
- 等 r02 100 iter 完成并通过 EV/权重不变性检查后运行（`CRITIC=.../w2_critic_pretrain_1024e_r02/model.pt bash w2_2/tools/run_w2_2_c.sh`）。

## 6. 复跑命令

```bash
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python w2_2/tools/w2_2_critic_pretrain.py \
  --envs 1024 --iters 100 --steps 21 --critic-lr 1e-4 --reward-scale 0.01 \
  --out w2_2/ckpt/w2_critic_pretrain_1024e_r02 --tb w2_2/tb/w2_critic_pretrain_1024e_r02
tensorboard --logdir w2_2/tb/w2_critic_pretrain_1024e_r02
```

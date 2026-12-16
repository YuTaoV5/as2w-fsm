# AnyMotion AS2-W 复现记录（优先在 P3）

- 日期：2026-12-16（CST）
- 主机：P3（`<P3-IP>`），24 核 / 62 GiB / RTX PRO 4500 Blackwell 32 GB
- 方式：**CPU MuJoCo + ONNX Runtime**；没有使用 GPU，没有连接真机，没有下发 LowCmd。P3 上原有的两个 IsaacLab 训练没有被停止或改动。
- 源码：AnyMotion **tag v0.1.0**，commit `5c5a24ddf89998cc13be3d249146c6f9efbb98b3`
- 环境：`/home/robot/venvs/supermimic`（Python 3.12.3；torch 2.12.1+cu130；mujoco 3.11.0；mjlab 1.6.1；mujoco_warp 3.11.0；numpy 2.5.5），另加 CasADi 3.8.2；官方 ONNX 评估分别用 ORT 1.32.0 和 1.23.2 各跑了一次，结论一致。

## 结论（TL;DR）

1. **AnyMotion 官方 as2w 权重：104/104 技能全部复现通过 CPU strict。**  
   Release 的 `best.pt` 重新导出 ONNX、以及直接使用 Release 自带的 `web/policy.onnx`，两条路径都是 `cpu_tracked_to_end = 104/104`、`cpu_success_strict = 104/104`，与官方发布的 CPU 结果一致。官方 release 中 as2w 只有一份 `best.pt`（没有中间 checkpoint），因此“所有已有权重”对官方 as2w 就是这一份策略 + 一份导出 ONNX。
2. **P3 已有 `as2w-stunt-mimic` 交付包：42 个权重全部复现完成。**  
   42 个 run 的核心指标和全部 pass 门与交付包自带的 `eval.json` **逐项一致**（42/42 OK）。但其中真正通过门控的很少：`pass_functional = 6/42`、`pass_track = 1/42`、旧 `pass = 1/42`、`pass_functional_tail = 3/42`。42 个权重覆盖 29 个不同 motion 标签。
3. 以上均为**仿真复现**，不是实机结论，也没有做新的训练或调参。

## A. AnyMotion 官方 as2w（104 技能）

来源资产与校验：

| 资产 | SHA-256 |
|---|---|
| `mimic_policies.tar.gz` | `33ff3912a276236c351f135fab2cdfdf861e3e32b515ace443045d6271b3a645` |
| `to_trajectories.tar.gz` | `7279373f0003066d82d81ffc2b251950857cbcfcba8a7f7f09b472c7d1f4f72a` |
| `as2w/best.pt` | `54b1a48d4c0f4cfd089890fe2c9403bfd0ee779cfdb29e308d4782b9d64f09e1` |
| `as2w/web/policy.onnx` | `6dd593acf9028d9e390d266f5d801d7cc5ccddc3a5dd65d886efa930fe4390a5` |

`to_trajectories.tar.gz` 内已有 `outputs/anyflip/motions/as2w/*.npz` 共 104 条 50 Hz 参考，不需要重新跑 AnyTO。

结果：

| 评估路径 | tracked to end | CPU strict | GPU strict | max PMSM env | max self-pen |
|---|---:|---:|---:|---:|---:|
| Release `best.pt` 重新导出 ONNX（`web_full`） | 104/104 | **104/104** | 未跑 | 1.0 | 11.236 mm |
| Release 自带 `web/policy.onnx`（`web_released_ort123`） | 104/104 | **104/104** | 未跑 | 1.0 | 9.253 mm |
| 官方发布 `web/cpu_eval.json` | 104/104 | 104/104 | 104/104 | 1.0 | 8.36 mm |

分家族（`best.pt` 复现）：pitch 35/35、twist 18/18、roll 18/18、jump 27/27、transition 6/6，全部通过。

**数值注意：** pass/fail 与官方一致，但逐 clip 的数值误差（`drot`、位置等）不是逐位相同的。已经排除的差异：源码是 v0.1.0 release 对应 commit，MuJoCo 版本与发布一致（3.11.0），把 ONNX Runtime 从 1.32.0 换成 1.23.2 也不改变结果。剩余差异可能来自发布环境（Python 3.13 / torch 2.15）和本机（Python 3.12 / torch 2.12）及 CPU 数学库差异；本次没有继续隔离。**结论以 104/104 strict 通过为准。**

证据位置（P3）：

- Release 脚本/资产：`/home/robot/anymotion-20261216/release/extract/`
- 104 条参考：`/home/robot/anymotion-20261216/release/extract/outputs/anyflip/motions/as2w/`
- `best.pt` 复现结果：`/home/robot/anymotion-20261216/repro_official/as2w/web_full/`（`cpu_eval.json`、`policy.onnx`、`scene.mjb`、`reference/`）
- Release ONNX 复现结果：`/home/robot/anymotion-20261216/repro_official/as2w/web_released_ort123/`
- 逐技能表：`/home/robot/anymotion-20261216/repro_official/as2w/official_skills.csv`

## B. P3 已有 as2w-stunt-mimic 权重（42 个）

- 交付包：`/home/robot/as2w-stunt-mimic-20261210/delivery/as2w-stunt-mimic-sim-pkg-20261210`（42 个 run，29 个不同 motion 标签）。
- 先跑包内 `verify/verify.py`：**13/13 checks passed**（ONNX 与 actor 数值 parity 最坏 1.92e-6）。  
  注：`verify.py` 默认在交付包内写 `out/verify/verify_report.json`，未改权重和数据。
- 用包内 `sim/eval_closedloop.py` 对每个 run 按原参考、原 seed、原 reset-mode 重跑；环境用 `mujoco 3.2.3 + onnxruntime 1.23.2`（与交付包标定环境一致）。
- 结果：**42/42 的核心指标与 pass 门完全一致**；逐 run 结果见本地 `stunt42_repro_summary.csv`，完整记录见 P3 `/home/robot/anymotion-20261216/repro_stunt_pkg/`。

门控统计（复现结果，与交付包 `eval.json` 一致）：

| 门 | 通过数 |
|---|---:|
| `pass_functional` | 6 / 42 |
| `pass_track` | 1 / 42 |
| `pass` / `pass_v2` | 1 / 42 |
| `pass_functional_tail` | 3 / 42 |
| `stance_pass` | 7 / 42 |
| `limits_pass` | 19 / 42 |

`pass_functional` 的 6 个：`H2Q_jump_s0`、`Q2Q_jump_s0`、`Q2Q_jump_s0_100iter_redo`（唯一 `pass_track`）、`Q2Q_back360_s436_warm_opt`、`Q2Q_left360_s450_dr`、`control_backflip_s436`。  
`pass_functional_tail` 的 3 个：`Q2Q_back360_s436_warm_opt`、`Q2Q_left360_s450_dr`、`control_backflip_s436`。

复现注意：`Q2F_front450_s436_dr` 的验收参考不是较旧的 `data/refs_opt/Q2F_front450.npz`，而是 **`data/refs_opt/Q2F_front450_opt2.measure.npz`**（原报告中的 `opt_frontflip/refs/Q2F_front450.measure.npz`，SHA-256 `74a4e35f...`）；用错参考会得到完全不同且失败的结果。其余 run 用 `data/refs/<motion>.npz` 或 `data/refs_opt/<motion>.npz`，`control_backflip_*` 用 `data/warmstarts/backflip-reference.npz` 加 `--reset-mode settle`。

## C. 复现命令骨架

P3 官方 as2w（best.pt → CPU 全量 104）：

```bash
SRC=/home/robot/anymotion-20261216/anymotion-src
WORK=/home/robot/anymotion-20261216/repro_official/as2w
cd "$SRC"
CUDA_VISIBLE_DEVICES="" \
PYTHONPATH="$SRC:/home/robot/anymotion-20261216/pydeps" \
nice -n 10 /home/robot/venvs/supermimic/bin/python -u \
  -m anyflip.mimic.scripts.export_web "$WORK" --out "$WORK/web_full" --workers 8
```

P3 已有 42 权重：

```bash
cd /home/robot/anymotion-20261216
nice -n 10 /home/robot/venvs/mujoco/bin/python replay_existing_weights.py
```

## D. 未覆盖 / 边界

- 没有跑 GPU strict 评估：P3 的 GPU 正在被两个 IsaacLab 训练占用，本次选择 CPU ONNX 官方路径，避免干扰。
- 没有做新的训练、没有重跑 TO、没有做实机或 CPRO 部署。
- 没有覆盖 P3 上其它 AS2-W 线的权重（`as2w-supermimic` 的行走/楼梯权重、`as2w-ultra` 的后空翻/侧空翻等），这些使用不同的观测/动作合同和验收脚本；如果“所有已有权重”也包含它们，需要另开一轮按各自 harness 复现。

## 本地证据文件

- `official_skills.csv`：104 个官方技能逐条结果
- `official_bestpt_cpu_eval.json` / `official_released_onnx_cpu_eval.json` / `official_published_cpu_eval.json`
- `stunt42_repro_summary.csv` / `stunt42_repro_summary.json`：42 个已有权重的复现汇总
- `stunt42_verify.log`、`stunt42_repro.log`、两个官方评估日志
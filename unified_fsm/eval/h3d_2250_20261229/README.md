# H3D 2250 接入同一仿真窗口 · 2026-12-29

P3 正式目录为 `/home/robot/unified_fsm`，入口 SHA256 从 `44752968543deae1d432fc6fe066db456a2db233911c367d5e25f9126f48aec1` 更新到 `bca2b07ffa15d77b974fb37de8b4f6c1ceacf41c41af3a875770bb4591fb78b8`。[改前指纹](before.sha256) · [新文件指纹](update.sha256) · [来源](source.sha256)。原文件备份在 `/home/robot/fsm-h3d-gb3MFy/before`。仅供仿真，未改训练、运行中的进程或实机部署。

## GitHub 主交付

从仓库根目录执行 `./run.sh` 直接启动 H3D。使用 `sha256sum -c SHA256SUMS` 核验发布文件。下文的入口指纹和 update.sha256 记录 P3 独立目录的原始集成版本。仓库发布版另更新了启动器、终端提示、说明与测试。物理场景、权重和控制合同保留原始字节。

## 使用

默认 D05 向上两次到第 10 档 H3D 2250。或使用 `]` 和 `./run.sh --model h3d`。手柄保留原有量程，满杆 1.2 m/s，按住 L2 推满为 0.48 m/s。L1/R1 保留权重、切位置并复位。平地执行 AnyMotion 并成功回站后回到 H3D，松杆保持，推杆恢复。场景名称与地形真值不进入网络。

## 权重与运行合同

- 基于 `as2w-unitreestyle 5a109e6a27d30c401db969504f73f6921cc01feb`，已核对[快照 157 文件](check.json)和[原树 102 文件](live.json)。来源为 `/home/robot/as2w-blind-high3-20261229/r01/runs/h3d` 的 `model_2250.pt`、`contract.json` 和 `eval_02251`。检查 H3_SAVED、内部轮次、导出 SHA 和 actual_runtime_flags 后使用该轮原始 ONNX。PT 保留在训练目录。[对拍](../../models/h3d_2250/parity.json)覆盖平地、上楼、下楼各 480 帧，最大绝对差 2.8611e-6，小于 5e-5。
- 新集成标识 `H3-SIM-r01-h3d-2250-f160-shared-r1`。原样复用 [repro/controller.py](../../models/h3d_2250/controller.py) 和 [deploy.yaml](../../models/h3d_2250/params/deploy.yaml)。replay45 采样，10 帧分项历史 560→16，原航向误差和步态相位，50 Hz，腿目标偏置 + 0.25a，轮速目标 8a。髋和大腿 40/2、小腿 60/3、轮 0/1，驱动力矩上限 60/60/90/15 Nm。按关节名绑定，读写 sign 独立检查均全 +1。复用现有四个轮执行器，以单位增益接收每 5 ms 显式计算的轮力矩，含原驻车。切出时恢复旧执行器配置。
- 继续使用 `env/world_f160.xml`（SHA256 `60649aff20f5a0b2dfcad1dd78798e82561bf82c9b13a3c70d1e9a04f187f1ee`）和原复位姿态。训练回放的球轮、名义摩擦 0.6、迭代 10 与当前场景的圆柱/网格、摩擦 1.0、迭代 100 有差异。未替换世界、修改物理参数、套用第二套机器人配置或加自动对正。

## 验证范围

- 原合同短测见 [summary](summary.json) 和 [逐项记录](screen.json)。静止、直行、倒车、左右侧移、左右弧线、推扰、3 m/s 巡航、15/17 cm 上下梯各 6/6，合计 78/78，跌倒 0。此项为原评测器成绩。
- [统一场景](routes.json) 单独测直行 0.48 m/s。flat、lab、wide、long、flightB、flightC 各正向 1 次和 seed 101–106 的 ±2° 初始航向 6 次，各到达 7/7，转保护 0。平地看 4 s 前进超过 1.5 m，楼梯看 13 s 内首次进入平台内缩区并保持行走状态。详见 [route](../../tests/test_h3d.py)。只检查到达，未验收停顶、长程、下楼或步态一致性。
- 引用官方基准：root 高于接触面约 0.39 m、pitch −32.3° 至 +15.7°、单轮抬升约 4–7 cm、周期 0.43–0.57 s、轮持续滚动 6–11 rad/s，来自《官方楼梯步态基准》§2–§4。楼梯参考值不作为平地判据。
- [窗口回归](gui.log) 使用 Xvfb 与模拟 DualSense，单窗口内验证 PP5 与 H3D 双向切换、100 号动作回切、推杆继续走、相机和位置切换。[全套回归](test_unified_fsm.log) 105 项通过，已有 F160 lab yaw+10、flightB yaw+0 两项失败保持不变。另见[动作回切](test_motion_return.log)与[共用模型](test_shared_world.log)。
- 继续训练未评定，晋级未放行。未跑完整长程矩阵，未做现场手柄或真机测试。

## 在 P3 原始工作区复跑

```bash
cd /home/robot/unified_fsm
sha256sum -c eval/h3d_2250_20261229/update.sha256
r=$HOME/as2w-blind-high3-20261229/r01
s=$HOME/.codex/skills/as2w-p9500/scripts
root=$HOME/as2w-p9500-baseline-5a109e6
out=$(mktemp -d)
"$r/.venv/bin/python" -B "$s/parity.py" "$r" h3d 2251
"$r/.venv/bin/python" -B "$s/bench.py" "$root" "$r/runs/h3d/eval_02251" "$out/screen"
py=$HOME/IsaacLab/.venv/bin/python
"$py" -Bu tests/test_h3d.py "$out/routes.json"
LP_NUM_THREADS=2 xvfb-run -a -s "-screen 0 800x600x24" "$py" -Bu tests/test_pad_viewer.py --h3d
"$py" -B tests/test_shared_world.py
"$py" -B tests/test_motion_return.py
"$py" -B tests/test_unified_fsm.py
```

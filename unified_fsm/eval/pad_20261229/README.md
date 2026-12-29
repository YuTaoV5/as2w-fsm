# P3 unified_fsm 手柄回归 · 2026-12-29 · SIM_ONLY

[键位及启动方式](../../README.md) · [主界面截图](ready.png) · [AnyMotion 截图](armed.png)

## 版本和范围

P3 路径为 `/home/robot/unified_fsm`。主入口 `unified_fsm.py` 的 SHA256 由 `eef695791a8afe5916179444cfd255616b8169fc11332ab386cc155f2fb750cc` 更新为 `6dfac425bd8881dfc568b53a62fc52af484d8b9674455df469de6a92c8d278fb`。更新清单在 [update.sha256](update.sha256)，[原文件指纹](baseline.sha256) 对应 P3 备份 `/home/robot/fsm-pad-NAlDk7/before`。同级 stage 目录为隔离验收副本，复用 P3 同一套环境和模型。同步后已在正式目录核对八个文件的指纹，并用 run.sh 无窗口启动。

默认模型 `models/him_p9500_d05/policy.onnx` SHA256 为 `66fcab5664429aeb29d26491719085cb98f61d79eb709939cf3034b74f83fe75`。旧环境 `/home/robot/as2w_fsm/as2w_fsm.py` SHA256 为 `96251e84970f2a93c968435dbe28dbb2608c20114ab604cfd64b85027a9f430f`。本次只复用现有策略和控制路径，未写入权重、变更增益或执行真机操作。

## 检查结果

- [GUI 回放](finalgui.log) 使用 Xvfb 和管道模拟 Linux evdev 报文，经过实际手柄读取线程、MuJoCo viewer、FSM 和模型。验证三次进入 AnyMotion，分别用 Start、R1、L2+↑ 返回，验证 D05 与 D04 双向切换、L1/R1 往返、主环境暂停、自由视角参数保留、位置跟随、四段 CSV 独立保存以及只打开一次输入设备。第 100 号 Q2Q_jump 播放后回 FACTORY_STAND，日志 pass=True。[目录](amlist.log) 包含 104 个动作。本轮未逐个播放其余动作。
- P3 只读检查识别出 Sony DualSense，路径 `/dev/input/event6`，8 个轴均可读取。未由现场人员逐键实测。启动后若已有旧仿真窗口，请先正常退出旧会话，避免双进程同时接收按键。
- [更新前](baseline.log) 103 通过、2 失败，[更新后](suite.log) 105 通过、2 失败。新增两项覆盖九档反向切换及八个场景的双向循环、起点和 READY。两次失败均为原有 F160 lab yaw+10°、flightB yaw 0° 用例，失败记录一致。这里只比较回归记录，不作运动验收。
- [本体输入隔离测试](proprio.log) 9 个模型共 6480 帧通过。[正式入口](headless.log) 在 flat 场景以 D05 进入 READY。

## 复跑

在 P3 执行以下命令。综合测试因保留的两个失败用例会返回非零状态。

```bash
cd /home/robot/unified_fsm
PY=/home/robot/IsaacLab/.venv/bin/python
sha256sum -c eval/pad_20261229/update.sha256
./run.sh --headless --lane flat --seconds 0.06 --view follow
./run.sh --list-anymotion
xvfb-run -a -s "-screen 0 1600x1000x24" "$PY" -Bu tests/test_pad_viewer.py
"$PY" -B tests/test_proprio.py
"$PY" -B tests/test_unified_fsm.py
```

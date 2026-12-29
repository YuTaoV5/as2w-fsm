# P3 单窗口、同场景回归 · 2026-12-29 · SIM_ONLY

[操作表](../../README.md) · [主界面](ready.png) · [原场景中的动作菜单](armed.png) · [逐动作结果](catalog.json)

## 本次改动

P3 正式目录为 `/home/robot/unified_fsm`，修改前入口 SHA256 为 `6dfac425bd8881dfc568b53a62fc52af484d8b9674455df469de6a92c8d278fb`，新入口为 `66c76da0c34cde96a493cdb10b6d91f63b6e8cb7b203b70d559f4ab8adf5225d`。隔离验证目录为 `/home/robot/fsm-one-wsUr9X/stage`，原文件保存在同级 `before`。见[原文件指纹](baseline.sha256)、[更新清单](update.sha256)、[输入文件指纹](inputs.sha256)。

- 本次使用 `env/world_f160.xml`，SHA256 为 `60649aff20f5a0b2dfcad1dd78798e82561bf82c9b13a3c70d1e9a04f187f1ee`。GUI 只启动一个 viewer，主循环持有同一份 MjModel、MjData、相机、输入线程和 CSV。打开菜单、播放、收起菜单无窗口重建、切目录、状态回滚或隐式重置。显式 L1/R1 等场景重置保留。关闭窗口结束会话。
- AnyMotion 版本 `as2w-am-v010-f160-shared-r2`。从原资源目录校验并读取策略、参考轨迹、推理与指标代码，使用主场景 5 ms 步长、implicitfast 和 elliptic。动作的 PD、限幅、观测历史和每控制帧 4 步由发布合同驱动。未改质量、惯量、地面摩擦和求解器。最后一个策略帧之后，回站阶段用实测髋位差的一半做平滑补偿，幅度限于目标站姿髋角绝对值的一半。补偿结束后保留 40 拍原站姿检查，仍执行原来的 0.15 rad 误差上限。
- V12 版本 `as2w-v12-f160-shared-r1`。C++ 只保存控制历史，直接推进现有模型和数据。起身保持原 800 Hz 力矩内环，每个主步分为 4 个 1.25 ms 子步。每个 40 ms 的控制块返回时恢复步长、执行器和外力。没有另读 XML、创建第二个模型或替换地形。旧的单独环境评估不可作为新版验收。
- `--anymotion-menu`、`--anymotion` 与兼容参数 `--legacy-as2w` 都走当前入口。旧的独立项目和外部历史实验未改。磁盘更新不会替换已启动进程中的 Python 模块。

## 验证范围与结果

| 验证 | 结果 |
|---|---|
| [Xvfb 图形回放](finalviewer.log) | 417 行、单个 CSV。模拟 evdev 报文，三次切换菜单，播放 #100、切相机、场景和权重，检查单窗口、同模型、同数据、连续物理时间和实际落点。未做人工逐键测试 |
| [正式目录串联测试](shared.log) | V12 → #100 → D04 → #100 → Select，中间无重置。检查对象身份、物理参数、时间不回退、无残留外力 |
| [正式目录无窗口入口](cli.log) | flat，#100 Q2Q_jump 回站且通过 |
| [起身矩阵](v12.log) / [本体输入隔离](proprio.log) | 5/5，9 个模型 6480 帧 |
| [综合回归](suite.log) | 105 通过、2 失败，与[前版](../pad_20261229/suite.log)一致。原有 F160 lab yaw +10° 和 flightB yaw 0° 用例仍失败 |

## 动作目录回放

固定 flat，每项从该起点显式重置，按目录顺序各一次，包含所需的 Q/H/F 过渡。104 项均完成动作并回到 FACTORY_STAND，93 项通过全部轨迹与 PMSM 检查。以下 11 项仍记失败。

| 编号 | 结果 |
|---|---|
| 3 | F2F_back720 的 xy_end 为 0.536 m，超过 0.35 m |
| 30、63、85 | 电机包络峰值依次为 1.1652、1.2331、1.1836，上限 1 |
| 11、22、41、47、53、61、87 | 峰值 1.0000000000000002，原判据统计到大于 1 的样本，未放宽阈值 |

这是确定性的单场景功能回放。不能据此推断连续串联、任意地形、任意速度入场或真机表现。

## P3 复跑

```bash
cd /home/robot/unified_fsm
PY=/home/robot/IsaacLab/.venv/bin/python
sha256sum -c eval/shared_world_20261229/update.sha256
sha256sum -c eval/shared_world_20261229/inputs.sha256
./run.sh --anymotion 100 --lane flat
"$PY" -Bu tests/test_shared_world.py
xvfb-run -a -s "-screen 0 1152x720x24" "$PY" -Bu tests/test_pad_viewer.py
"$PY" -Bu tests/check_motion_catalog.py
"$PY" -Bu verify_v12.py
"$PY" -B tests/test_proprio.py
"$PY" -B tests/test_unified_fsm.py
```

动作目录脚本最后一行为完整 JSON，上一行为数量统计。综合回归会因两项已知失败返回非零状态。

# P3 平地动作自动回切 · 2026-12-29 · SIM_ONLY

在 `/home/robot/unified_fsm` 的单窗口版本上改动。入口 SHA256 从 `66c76da0c34cde96a493cdb10b6d91f63b6e8cb7b203b70d559f4ab8adf5225d` 更新为 `44752968543deae1d432fc6fe066db456a2db233911c367d5e25f9126f48aec1`。见[基线](before.sha256)、[更新文件](update.sha256)与[同场景输入](../shared_world_20261229/inputs.sha256)。原文件在 P3 `/home/robot/fsm-auto-ZP8yRB/before`。

按住 R2 后用方向键选动作，扣 L2 播放。只扣 R2 再扣 L2 就播放上次选择，首次为 100 号。动作通过原有检查后自动收起菜单，保留实际落点，重置原平地策略历史。F160 直行模式回最近的平地权重，初始为 D05。HOLD 段用原站定控制器 `factory-stand-post-motion-r1` 防止零指令前移。松开扳机并让摇杆回中后，第一次新指令即按选定策略的原始增益行走。没有增加场景、修改物理参数或替换权重文件。

- [104 个动作](catalog.json) 每次从同一 flat 起点、D05 开始，在同一个模型和数据对象上运行。93 个通过后进入 D05 的 F160WALK，11 个未通过并保留 FACTORY_STAND，编号为 3、11、22、30、41、47、53、61、63、85、87。F160WALK 是状态名，权重见 model。动作中断保留 PASSIVE 和显式重置处理。
- [回切](return.log) 覆盖 spawn 的 98 和 100 号、flat 的 100 号，包含 D05、D04、v454、F160 回退。五组从回切时刻到 100 控制拍后的水平净位移均小于 0.4 mm，随后侧移指令生效。另测 3 号未通过后保持站定。连续播放 98、98、100、100，四次均能回切并转向。
- [单窗口](viewer.log) 为 Xvfb 下 MuJoCo 实际窗口和模拟 DualSense 输入，含权重、相机、L1/R1、动作后直接推杆和单一日志检查。[共用场景](shared.log) 测试覆盖 V12、连续动作、Select 中断。[综合回归](suite.log) 105 通过，原有 F160 lab yaw+10、flightB yaw+0 两项仍失败。仅验证仿真交互，无现场手柄、真机或运动放行结论。

## P3 复跑

```bash
cd /home/robot/unified_fsm
py=/home/robot/IsaacLab/.venv/bin/python
sha256sum -c eval/auto_return_20261229/update.sha256
"$py" -Bu tests/test_motion_return.py
"$py" -Bu tests/test_shared_world.py
xvfb-run -a -s "-screen 0 960x640x24" "$py" -Bu tests/test_pad_viewer.py
"$py" -Bu tests/check_motion_catalog.py
"$py" -B tests/test_unified_fsm.py
```

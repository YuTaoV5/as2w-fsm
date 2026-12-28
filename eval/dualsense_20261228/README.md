# 原版 FSM 的 DualSense 操作 · 2026-12-28

仅用于 P3 的 MuJoCo 仿真。在 `/home/robot/as2w_fsm` 运行 `./run.sh`，启动时自动识别手柄。默认选中 100 跳跃。按住 R2，机器人上方显示动作编号、名称和类别。摇杆在接入和动作结束后需先回中。建议先在空旷平地使用。

| 操作 | 仿真响应 |
|---|---|
| R2 + ← / → | 上一项 / 下一项，编号 1–104 循环。按住 0.45 s 后每 0.12 s 移动一项 |
| R2 + ↑ / ↓ | 上一类 / 下一类，切至该类第一个编号 |
| R2 + L3 | 预览当前选择 |
| R2 + R3 | 执行当前选择，按住不会自动重播。R3 是右摇杆按下 |
| R2 + □ / △ / ○ | 直接执行 100 跳跃 / 82 后腿站立 / 70 前腿倒立 |
| R2 + L1 / R1 | 直接执行 103 左侧翻 / 94 后空翻 |
| 单按 R3 | 保留 F160，单按 □ 回到 v449 |
| × 或 PS | 清零移动输入，取消尚在等待刹停的 AnyMotion 请求。不会打断已开始的动作 |
| Select（Create） | 中断并进入 PASSIVE，原有 S8 会尝试起身 |
| Start（Options） | 显式复位仿真 |

R2 按到底再用组合键。按下阈值 >180/255，保持阈值 >120/255，半按期间阻止组合键落回普通动作。选择不播放，只有确认和五个快捷键直接请求动作。播放期间不排队。原摇杆速度范围、L2 慢速、普通方向键和空翻保持原映射。103 在既往测试中部分朝向落点超差，详见[动作报告](../anymotion_live_20261227/README.md)。

## 验证

P3 只读识别 Sony DualSense USB 手柄，当前事件节点 event6。摇杆和扳机为 0–255，方向键为 −1 至 1。事件号会变化，优先自动检测。连接验证见 [monitor.log](monitor.log)，未要求现场逐键操作。用合成 evdev 报告测试 104 个编号选择和确认、五个类别、快捷键、同时按键优先级、重连前清理、丢包、摇杆回中、按住重复。虚拟窗口从 100 浏览到 101 再回到 100，按 R2+R3 后进入 ANYMOTION 并回站。见 [pad.log](pad.log) 和 [375 拍轨迹](pad.csv)。不代表 104 项运动验收。

输入修改前 as2w_fsm.py SHA256 为 766f6be9bce31ea567526b1a2e47f67a62155b68180d39ab83cd6d6acc0da8fd，修改后 f7413f6f304a72dee71fb4df0aea4114758b1ce942bc63cbac0c143afd593ff3。其余见 [source.sha256](source.sha256)。策略、物理模型、增益与部署代码未修改。

在 P3 原版 FSM 目录复跑，第一条命令只读监视输入，不打开仿真窗口。其余测试用合成事件，不向系统注入输入。

```bash
./run.sh --gamepad-test 5
export PATH=/home/robot/venvs/mujoco-l40match/bin:$PATH CUDA_VISIBLE_DEVICES="" LIBGL_ALWAYS_SOFTWARE=1
python tests/test_gamepad_unit.py
python tests/test_anymotion_switch.py
xvfb-run -a python tests/test_anymotion_pad.py --viewer "$(mktemp)"
```

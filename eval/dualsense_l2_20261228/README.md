# DualSense 双扳机确认 · 2026-12-28

在 P3 的 /home/robot/as2w_fsm 运行 `./run.sh`。按住 R2，方向键左右选动作、上下换类别，保持 R2 按下，再扣下 L2 确认。先松开 L2 才能再次确认。反过来按或同一输入包同时按下不会触发。R2 + 右摇杆按下（R3）仍可确认，单独 L2 仍为慢速。其余操作见[原手柄说明](../dualsense_20261228/README.md)。

仅用于原版 MuJoCo FSM。主脚本基线 f7413f6f…，更新后 70090fddb12b4b5c9e0edab1ba4190482d7e1e34bb91ec7c83626288249a8d13。用合成输入和 Xvfb 验证从 #100 浏览到 #101 再返回 #100，双扳机触发跳跃并回站。未人工逐键测试。见 [pad.log](pad.log)、[轨迹](pad.csv)、[指纹](source.sha256)。

```bash
cd /home/robot/as2w_fsm
LIBGL_ALWAYS_SOFTWARE=1 CUDA_VISIBLE_DEVICES="" xvfb-run -a /home/robot/venvs/mujoco-l40match/bin/python tests/test_anymotion_pad.py --viewer "$(mktemp)"
```

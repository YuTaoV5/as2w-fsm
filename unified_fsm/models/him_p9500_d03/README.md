# HIM-P9500-D03 long01 ppo_0100（PP5 的 slow 专家；不单独选择）

- `ppo_0100.onnx` SHA **`019d7961bfbebf8695783c17157790829dfc5f57635ddbe5f2e3bc85e0def25b`**（1,253,305 B）
- `ppo_0100.runtime.json` SHA **`075d217c03795a312607beccb94bec3f5dc8910511bd4446e1885f1e322b8d37`**
- 来源：P3 `/home/robot/as2w-him-p9500-d03-20261228/long01/ppo_0100.onnx`；PP5 manifest `contract_sha.d03 = 075d217c…`；`HIM342/W2` 合同与 D04 相同（实测轮 dq、q−q0 轮槽0、leg .25/wheel 10/alpha1.0、无 cap/soft、**NO-CLAMP ±1000**、legs 55/2、wheels 0/2、50/200 Hz、无 heading/gait）。
- **仅用于 `him_d04_pp5` 的 slow 专家**（PP5：低头前进 >4.5° 且入口 cmd<0.51 时选择 D03；否则 D01 dag2；常态 D04 s032）；FSM 不提供独立键位/`--model` 选择它。`--policy-him-d03` 可覆盖路径（SHA 校验）。
- 不要单独把它当 D04 或 D01 的替代；PP5 的验证与限制见 `../him_d04_pp5/README.md`、`../../eval/pp5/`。

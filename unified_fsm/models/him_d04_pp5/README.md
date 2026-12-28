# HIM-D04-032-PP5 — student_032 的稳定优先高度过渡复合控制器（HOLD / SIM_ONLY）

> **这不是单个 ONNX 权重，而是复合控制器**：`high=D04 student_032` + `stable=D01 dag2` + `slow=D03 ppo_0100` 三个 HIM342 模型 + `pp5.py` 的过渡/姿态/零杆逻辑。**HOLD / SIM_ONLY / 研究非候选 / 不可真机**。
> FSM 键名 **`him_d04_pp5`**；**键盘 `t`** / `--model him_d04_pp5` / **手柄 D-pad ↑ 第8档**（2000→3500→4000→7000→A500→HIM-D01→HIM-D04-032→**PP5**→2000）；默认仍 `w3l_2000`。
> HUD：`HIM-D04-032-PP5  [SIM_ONLY/HOLD]`；左下 `t=PP5`。

## 来源与文件

- 用户提供：`X:\Items\as2w-ultra\03-仿真sim2sim\仿真证据\HIM-032-稳定优先过渡-20261228\HIM-D04-032-PP5-SIM_ONLY-20261228.zip`（1,623,913 B；SHA **`f743b754…`**）；原包 + README/manifest/summary/per_case/risks 在 `../../eval/pp5/`。
- `pp5.py`（processor，原样复制）：SHA **`19d95955c7dcf2e5de24cdc8b5d4ebaa8ed2b0f73085a38f94f783252d29817c`**；位于 `../../rc2_pp5/pp5.py`；`PP5Pilot` 只适配接口，不改过渡逻辑。
- 三个模型（均 HIM342/W2 合同，`actual_runtime_flags` 相同；`wheel_ctrlrange=1000` NO-CLAMP）：
  - high / student_032 = `../../models/him_p9500_d04/policy.onnx` SHA `0a7eb835…`（D04 joint01 student_032）
  - stable / D01 dag2 = `../../models/him_p9500_dag2/policy.onnx` SHA `a3d905fe…`（D01 DAgger2）
  - slow / D03 ppo_0100 = `../../models/him_p9500_d03/ppo_0100.onnx` SHA **`019d7961…`**（D03 long01 ppo_0100；runtime SHA `075d217c…`；仅 PP5 内部用，不单独提供选择键）
- 清单：`rc2_pp5/pp5_manifest.json`、`PP5.sha256`、`pp5_summary.json`、`pp5_extended.json`、`pp5_risks.csv`、`pp5_per_case.csv`；`policy_id = HIM-D04-032-PP5`；`sim_only true`、`promotable false`、`continue_training false`。

## PP5 逻辑（原包 README 摘要）

- 常态用 032；两组专家读**同一份 342 维历史帧**，**上一动作回填实际执行的融合结果**。无航向保持、无地图/路段/仿真位置/地面真高/未来指令/接触真值进入后处理；输入仅 IMU/重力投影/关节 q,dq/操作者命令。
- 重力投影估低头角 EMA .36；前进 cmd>0.08 且滤后低头 >4.5° 连续 2 拍进入；入口 cmd<0.51 用 D03 ppo_0100，否则用 D01 dag2；旧权重未退出时锁专家；至少 24 拍且回 ±3°、滚转/俯仰角速率 <0.6 rad/s 连续 16 拍才退出（不是地形识别器）。
- 动作按输出比例过渡：进入 ≤0.10/拍、退出 ≤0.045/拍；按两专家差值把切换贡献预算限制为腿 0.045 rad、轮 1.6 rad/s；所有权重变化拍共用比例限制（腿目标 ≤0.08 rad/20 ms、轮 ≤3.5 rad/s/20 ms）；下坡转向 ×0.78 + 平滑 .21；明显抬头前进 ×0.40 + .12 平滑；较大倾角后恢复姿态并混入标称站姿最多 44%；**PP5 另加零杆处理**：零指令、姿态稳、FK 伸展度 >0.415 m、实测轮速 <1.5 rad/s 持续 16 拍后轮速动作向零渐变最多 90%，新命令渐退；始终无 8/12 rad/s 目标上限。
- FSM 适配：`high` 拥有唯一共享 `OwnObserver`（`self.d04.obs`）；三个 ONNX 都读同一 `x`；`Transition.action` 后 `obs.set_last_action(a)`；`leg=default+0.25*a[:12]`、`wheel=10*a[12:]`；`apply_targets`、`sim.step(4)`；`_enter_walk`/`reset_lane`/切换均 `pp5.reset()`；`f160` 增益 + NO-CLAMP ±1000。

## PP5 原包评估（SIM_ONLY；原包 README；NEW FSM world 上 360 局）

| 固定指令回放 | 纯 mesh 原版 | 纯 mesh PP5 | GUI 原版 | GUI PP5 |
|---|---:|---:|---:|---:|
| 45 工况 × 8 初态，按场景完成 | 212/360 | **340/360** | 209/360 | **349/360** |
| 跌倒 / 越界 / 超时 | 51 / 82 / 15 | **0 / 15 / 5** | 38 / 97 / 16 | **0 / 7 / 4** |
| 两段手柄下坡转向 | 8/16 | **16/16** | 1/16 | **16/16** |
| 两段相对坡面高度波动 | 19.60 cm | **4.90 cm** | 18.69 cm | **4.36 cm** |
| 21 项正向下坡及扰动命令 | 67/168 | 156/168 | 65/168 | 162/168 |
| 连续上梯、平台、下坡转向 | 0/16 | 12/16 | 0/16 | **16/16** |
| 上梯直行及转向 | 32/48 | **48/48** | 32/48 | **48/48** |
| 反向下坡 | 12/16 | 12/16 | 11/16 | 11/16 |
| 平地完成 / 中位高度 | 72/72, 45.18 cm | 同原版 | 72/72, 45.48 cm | 同原版 |
| 全局轮速反馈连续越线 | 193/360 | 78/360 | 196/360 | 78/360 |

- 纯 mesh 新过 128 局、原过变失败 0；GUI 新过 141、原过变失败 1（brake 初始 12042）。上梯直行/转向 13/16、12/16→16/16，但轮速连续越线 1/16→6/16（mesh）、5/16→6/16（GUI）退化必须保留。
- 10 s 停车：两种物理各 32/32；最后 5 s 最低根高 42.77/42.81 cm；最后 5 s 相对窗口起点漂移 PP4 126.1/118.8 mm → PP5 **3.78/1.89 mm**（松杆起算最大移动仍 12.23/14.14 cm，非瞬停）；零杆 5 s 后给 vx=.40/wz=±.12，PP5 31/32、32/32 起步。
- 现场尺寸四级回放（旧纯 mesh）：原版 111/112、PP5 **110/112**；硬线 60→58，登顶且未触发 52→54；58 局首保护窗口均含轮速越线，PP5 轮反馈峰值 28.71 rad/s，111 局至少一次腿位置目标越界。
- **未解决/退化**：短梯轮速报警与腿目标越界未解决（轮速连续越线 78/360）；上梯姿态仍低（长梯根高相对踏面中位约 34.5–34.7 cm，低于官方基准≈39 cm）；坡上会让出高度；转向变柔；反向下坡仅 12/16/11/16；低速接近终点超时、上梯接下坡偏出路线、倒行下坡等见 per_case/risks；critic 未重训；无真机/独立第二引擎/完整旧门。**不能放行真机或替换交付包。**

## FSM 烟测（P3；F160-native world；sim2sim，不等同于原包 360 局/真机）

- **flat 满 W 3 s**：cmd (.8,0,0)，dx +2.53 m，vx_med .88（FSM 比源矩阵快），up_min 1.0，z_med **.453**；与 D04 flat 相同（平地常态用 032）。
- **flat 满 W 2 s → 零杆 1.5 s**：仍 F160WALK，zero_dx **0.109 m**，vx .006，up 1.0，z .454（PP5 零杆 coast 生效；原版 D04 零杆仍有明显蠕行）。
- **lab `--slow` 8 s**：F160WALK z .824 → FS z .86 up_min .96；**wide 满 W 4 s**：F160WALK z .814/up 1.0 → **FS z .94 up_min .94 稳定**（同 world 上 D04 是 FS→PASSIVE 摔；PP5 在此烟测稳）。
- 共享历史断言：`pp5.t.prev == pp5.last_action == d04.obs.last_action`；`pp5.high is d04, low is p9500, slow is d03`；`T.mode='pp5'`, `yaw_scale=.78`, `dwell=16`。
- 测试 `test_pp5_controller` 通过；综合 **100 OK / 2 FAIL**（2 FAIL 仍为原有 F160 lab+10°/flightB 楼梯；PP5 新增 2 条报告；W3 key/clamp/CLI、D-pad 8 循环、HUD 均含 PP5）。
- P3 当前 GUI PID **540523**（17:27:33 启动）早于 PP5 上传（18:1x），**仍是未加载 PP5 的进程**（用户活跃测试中，未打断）；需关窗重启 `./run.sh --lane lab` 后按 `t` / D-pad↑ 第8档测试。

## 边界

- **HOLD / SIM_ONLY / 研究非候选 / 暂不建议真机**；PP5 = 三个冻结 HIM342 模型 + 控制器，不是单权重；不替换 D04/原包/交付包，不改训练/部署/冻结权重。
- 原包评估数字来自 45 工况×8 初态/360 局（含旧四級 3.2.3 口径单独列出）；FSM 仅 flat/lab/wide 烟测 + 测试，不可当 360 局或真机验收；**短梯轮速/腿越界、上梯姿态、反向下坡、转向变柔**等仍开放。
- 默认权重/lane 未变（`w3l_2000`/`spawn`）；D04 仍 `y`；PP5 `t`。

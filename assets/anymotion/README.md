# assets/anymotion/ — AnyMotion 官方 AS2-W 技能（104 个）

来源：AnyMotion **v0.1.0**（commit `5c5a24ddf89998cc13be3d249146c6f9efbb98b3`）官方 Release 的 as2w：
`web/policy.onnx`（SHA-256 `6dd593acf9028d9e390d266f5d801d7cc5ccddc3a5dd65d886efa930fe4390a5`）+ `reference/*.bin`（104 条 50 Hz 参考）+ `policy_spec.json`。
官方 `best.pt`（SHA-256 `54b1a48d4c0f4cfd089890fe2c9403bfd0ee779cfdb29e308d4782b9d64f09e1`）重导出 ONNX 与本文件是同一策略合同（官方复现两条路径均 104/104 strict）。

| 文件 | 说明 |
|---|---|
| `policy.onnx` | 官方 `web/policy.onnx`（30 MB；obs_hist[1,10,60] + goal[1,470] → action[1,16]） |
| `scene.xml` | 官方 mjlab AS2-W 场景；**仅改 `meshdir`** 为 `../../flat/meshes`（18 个 STL 与官方 `assets/` 逐字节一致，见 `eval/anymotion/README.md`），避免重复 30 MB 网格 |
| `reference/*.bin` | 104 个 clip 的参考（每帧 515 个 float32：goal 470 + ref_root_pos 3 + quat 4 + v 3 + w 3 + ref_q 16 + ref_qd 16） |
| `policy_spec.json` | 官方部署 spec（关节/动作缩放/PD/PMSM 参数/终止阈值/参考索引） |
| `golden.json`、`cpu_eval.json` | 官方导出的 golden 与 CPU 评估记录 |
| `clips.json` | 104 个技能的编号表（index = `policy_spec.json reference.clips` 顺序；含家族/帧数/官方通过标记）——FSM 组合键 `y+编号+回车` 用它 |

运行方式（FSM 内）：`y` + 编号(1–104) + 回车，或手柄 `R2 + □/△/○/×/L1/R1` 直选、`R2 + ←/→` 上/下一个、`R2 + ↑/↓` 家族、`R2 + R3` 重放 → `tools/anymotion_run.py` 在官方 mjlab 模型/场景的独立窗口里回放；
依赖 `mujoco>=3.11` + `onnxruntime` + `numpy`（P3 自动用 `/home/robot/venvs/supermimic/bin/python`，或设置 `ANYMOTION_PY`）。
104 个全部通过官方 strict（无剔除）。离线批量复验：`python tools/anymotion_run.py --all --headless --compare eval/anymotion/official_skills.csv`。
注意：AnyMotion 的机器人模型/默认站姿/PD 增益与 `flat/as2w_scene.xml`（Y23 v449 平地策略）不同，**不能**用 FLATWALK 的 obs/action 合同去跑。

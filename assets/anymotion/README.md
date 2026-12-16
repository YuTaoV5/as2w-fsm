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
| `scene_323.xml` | `scene.xml` 的 mujoco 3.2.3 兼容副本（去掉 3.2.3 不支持的 texture `colorspace`、light `type`、option `ccd_iterations`；语义等价；在本仓库 venv mujoco 3.2.3 下复跑 104/104 strict，供 `tools/anymotion_run.py` 自动回退） |

运行方式（FSM 内，2026-12-16 起**并入 FSM 本体世界/窗口**）：默认模型 `flat/as2w_scene_any.xml`（`flat/make_any_scene.py` 由 `flat/as2w_scene.xml` + 本目录 `scene.xml` 生成：我们的地图 + Y23 机器人 + 官方 `robot/*` 机器人）；`y`+编号(1–104)+回车 或手柄 `R2+□/△/○/×/L1/R1` 直选、`R2+←/→` 上/下一个、`R2+↑/↓` 家族、`R2+R3` 重放、`R3` 重放/排队、`z`/`L2+R3` 循环、`L3`/`R2+L3`/`L2+L3` 列表；播放中再触发=排队（≤24）。由 `tools/anymotion_core.py` 在 FSM 进程内按官方合同运行（P3：`venv mujoco` = mujoco 3.2.3 + onnxruntime 1.23.2 即可；不再需要 supermimic/外部 runner/独立窗口）。
104 个全部通过官方 strict（无剔除）；本体世界单会话 104 clip 复跑 104/104 strict，与独立官方场景 104/104 通过/失败一致（`eval/anymotion/inworld_rerun.csv`）。离线批量复验（独立官方场景，保留对照）：`python tools/anymotion_run.py --all --headless --compare eval/anymotion/official_skills.csv`（mujoco≥3.11 用 `scene.xml`，否则自动回退 `scene_323.xml`）。
注意：AnyMotion 的机器人模型/默认站姿/PD 增益与 `flat/as2w_scene.xml`（Y23 v449 平地策略）不同，**不能**用 FLATWALK 的 obs/action 合同去跑；播放期间我们的机器人保持 FACTORY_STAND 站立在旁，官方机器人用空地 (6,−8)（或候选空地），结束后回到 FACTORY_STAND。

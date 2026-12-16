# eval/anymotion/ — AnyMotion 官方 104 技能复现证据

| 文件 | 说明 |
|---|---|
| `repro-20261216-README.md` | 2026-12-16 P3 复现记录（官方 `best.pt` 重导出 ONNX 与 Release `web/policy.onnx` 两条路径均 `104/104` tracked_to_end & CPU strict；42/42 Stunt 权重复现；含 SHA-256 与边界；内部 IP 已脱敏） |
| `official_skills.csv` | 104 个技能的官方/复现逐条结果（`bestpt_*` = P3 best.pt 复现；`released_onnx_task_success`；`published_cpu/gpu_task_success`） |
| `official_bestpt_cpu_eval.json`、`official_released_onnx_cpu_eval.json`、`official_published_cpu_eval.json` | 对应评估 JSON（含逐 clip 指标） |
| `inworld_rerun.csv`、`inworld_rerun_20261216.log` | **并入 FSM 本体世界后的单会话 104 clip 复跑**（`flat/as2w_scene_any.xml`，P3 `venv mujoco` mujoco 3.2.3 + ORT 1.23.2）：`runs=104, full=104, strict=104`，与独立官方场景 `scene_323` 复跑 104/104 通过/失败一致；指标最大差 drot 0.0017°、ori_end 0.0046°、z_max 0、xy_end 0.0003 m；本体机器人 upright 1.0、结束 z=0.4484/FACTORY_STAND；37 s |
| `config_experiments_20261216/` | **配置对比实验**（2026-12-16）：`exp_anymotion_configs.py`（AnyMotion 104 clip × 4 环境配置 A 官方/B 官方选项+FSM 接触/C FSM 选项+官方接触/D FSM 全配置；逐条 CSV + `summary.json`）+ `exp_fsm_official_env.py`（本机技能在 FSM 环境 vs mjlab 环境）；结论见 `docs/anymotion-inworld-config-20261216.md` |
| `xml_scene_rerun.csv` | **本仓库 runner** 的复跑结果（`tools/anymotion_run.py --all --headless`；官方 `scene.xml` + `flat/meshes` + Release `web/policy.onnx`；venv supermimic：mujoco 3.11.0 / onnxruntime 1.32.0） |

## 本仓库 runner 的复跑结论（2026-12-16）

- `tracked_to_end` **104/104**、`task_success` **104/104**；与 `official_skills.csv` 的通过/失败 **104/104 一致**（分家族 35/18/18/27/6）。
- 数值与官方 best.pt 复现不是逐位相同（和官方复现本身与 published 的差异同量级；来自 XML vs MJB 闭环 + 浮点路径）：

| 指标 | 中位差 | 最大差 |
|---|---:|---:|
| drot (deg) | 0.04 | 2.95 |
| ori_end (deg) | 0.007 | 0.061 |
| z_max (m) | 0.002 | 0.019 |
| xy_end (m) | 0.005 | 0.027 |
| q_mean (deg) | 0.019 | 0.346 |
| max_pmsm_env | 0.003 | 0.083 |

- 复跑用 **scene XML**（官方 `scene.mjb` 为 107 MB，RM 改用 24 KB XML + 复用 `flat/meshes`，18 个 STL 与官方 `assets/` SHA-256 全一致）；官方 spec 记录 XML 与 MJB 闭环在 Q2Q_back360 上 root 位置差 ≤ 0.0064 m，两者均 strict 通过。
- 未做：GPU strict（复现时 GPU 被训练占用）、self-collision 审计（runner 未实现；官方复现 max self-pen 9.253 mm（Release ONNX）/ 11.236 mm（best.pt 重导出）/ published 8.36 mm）。
- 复现命令：
```bash
# P3 上（需要 mujoco>=3.11 + onnxruntime + numpy；supermimic venv 已满足）
/home/robot/venvs/supermimic/bin/python tools/anymotion_run.py --all --headless \
    --out /tmp/anymotion_all.csv --compare eval/anymotion/official_skills.csv
# 单个技能（带窗口回放，需 DISPLAY）
/home/robot/venvs/supermimic/bin/python tools/anymotion_run.py --index 100
```

## 并入 FSM 本体世界后的复跑（2026-12-16）

- 场景：`flat/as2w_scene_any.xml` = `flat/as2w_scene.xml` 世界地图 + Y23 机器人 + 官方 `robot/*` 机器人（`flat/make_any_scene.py` 生成）；FSM 默认模型。
- 运行：单 FSM 进程、headless、同一会话连续 104 个 clip：
```bash
./run.sh --headless --script "FACTORY_STAND:0.6,$(python -c 'print(",".join(f"ANYMOTION:{i}:1" for i in range(1,105)))')" \
    > /tmp/any_inworld_all.out 2>&1
```
- 结果：`runs=104, full=104, strict=104`；与独立官方场景复跑（`scene_323.xml`，同 venv）**104/104 通过/失败一致**；指标最大差（CSV 四舍五入 4 位）：drot 0.0017°、ori_end 0.0046°、z_max 0、xy_end 0.0003 m、q_mean 0、max_pmsm_env 0；本体机器人全程 upright=1.0、结束 z=0.4484、状态 FACTORY_STAND；总耗时 37 s。
- 同 venv 下官方场景 `scene_323.xml` 单独复跑：104/104 tracked & strict，与 `official_skills.csv` 104/104 一致（`/tmp/any323.csv`；与 3.11 结果一致）。`scene_323.xml` 与原 `scene.xml` 的差异仅去掉 3.2.3 不支持的 `colorspace`/light `type`/`ccd_iterations`。
- 说明：in-world 复跑保留 `--hold 1.0` 与 strict 指标；官方机器人仅在播放时参与接触（平时停放 (40,0) 且关闭碰撞）。播放时切换为官方配置（`dt 0.005 implicitfast iterations 10 ls 20`；地形/本机 solref 恢复 0.02 → 官方机器人-地面接触 solref 0.015；地面 µ 显式设 1.0，实际接触 µ=max(机器人 1.0, 地面 0.62)=1.0），结束后恢复 FSM 的 1.25 ms/Euler/solref 0.007。配置差异与"为什么采用双合同隔离"见 `docs/anymotion-inworld-config-20261216.md` 与 `config_experiments_20261216/`。
- 未做：GPU strict、self-collision 审计（与之前 XML 复跑相同，未新增）。

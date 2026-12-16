# eval/anymotion/ — AnyMotion 官方 104 技能复现证据

| 文件 | 说明 |
|---|---|
| `repro-20261216-README.md` | 2026-12-16 P3 复现记录（官方 `best.pt` 重导出 ONNX 与 Release `web/policy.onnx` 两条路径均 `104/104` tracked_to_end & CPU strict；42/42 Stunt 权重复现；含 SHA-256 与边界；内部 IP 已脱敏） |
| `official_skills.csv` | 104 个技能的官方/复现逐条结果（`bestpt_*` = P3 best.pt 复现；`released_onnx_task_success`；`published_cpu/gpu_task_success`） |
| `official_bestpt_cpu_eval.json`、`official_released_onnx_cpu_eval.json`、`official_published_cpu_eval.json` | 对应评估 JSON（含逐 clip 指标） |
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

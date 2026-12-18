# 回滚方案（P3 strategy 5 → v449 五阶段链基线）

## 现状
- 真机现有五阶段链（`v66glideland-fsall16-stair5-1216v3`，strategy 5 = **v449 L28/D6**，`v449.onnx` sha256 `1bda23a21beb179b3a28e1770e628b147499a34728cf5be2cecead9548f9f8de`）是**已验证的现场基线**。
- 本交付包 = **候选替换**（strategy 5 → P3 纯策略）；**尚未在真机/ARM64 构建验证**。现场如遇任何异常，按下列步骤回退。

## 回退触发条件（任一即回退/停止）
1. 保护表 HARD（腿速/轮速/腿力矩/轮力矩/roll>25°/pitch>40°/卡滞/空转/看门狗/急停）；
2. 操作员观察到：前轮悬空/后轮明显拖滚/侧倾明显大于 20°/跑偏/到顶不停/任何摔倒迹象；
3. 3 次尝试内出现 ≥1 次摔倒或 >2 次保护 HARD；
4. 通信/延迟异常（>50ms）或模型 SHA 校验失败。

## 回退步骤（现场）
1. **立即**：松 L1 / 按 X 急停（控制器进入阻尼保持/安全停）；人扶稳机器人。
2. 若已上机：切回 v449 包（原五阶段链 `strategy 5 = v449`，model `v449.onnx` SHA `1bda23a2…`；配置 `rollback/v449_deploy.yaml`、flags `rollback/v449_actual_runtime_flags.json`、说明 `rollback/v449_README.md`）。
3. 重新校验：SHA256 与 MANIFEST；启动审计日志；先零命令站姿/原地小步确认，再按原 v449 现场流程（只短段、0.30–0.32）。
4. 记录：回退时间、触发项、最后 200 帧 log（q/dq/tau/roll/pitch/L1/保护事件）、视频/照片；回传 Lead。

## P3 侧修复/重新部署
- 代码回滚：`deploy_patch/` 提供 `patch_tree_p3.py` 与 `git diff`（或反向 patch）；基线树见 `deploy_patch/README.md`（1215v1 五阶段树）。
- 配置回滚：strategy 5 恢复 `rollback/v449_deploy.yaml`；模型目录恢复 `v449.onnx`。
- 数据回滚：`deploy.yaml` 中 `motion_gate`、`model_sha256` 改为 v449 值；清空 P3 的 proprio/U8 状态。
- 复测：先离线回放 1217 `low_capture_fast.log` + 保护表；再台架；再低速短段。

## 保留的 v449 资产
- `rollback/v449_deploy.yaml`（v449 模型/观测/增益/限制）
- `rollback/v449_actual_runtime_flags.json`（obs 布局/动作解码/入口补丁）
- `rollback/v449_README.md`（v449 说明）
- `v449.onnx` SHA256：`1bda23a21beb179b3a28e1770e628b147499a34728cf5be2cecead9548f9f8de`

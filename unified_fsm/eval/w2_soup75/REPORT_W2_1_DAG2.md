# W2.1 · W2-DAG2 报告（2026-12-23）

> 范围：在 W2-BC2 alt3 学生 rollout 上做 W2-DAG2（approach/climb/top 用 K1012 m20 标签；top_stand 零标签；学生实际动作驱动；flat 数据 bc）。**SIM_ONLY**；未改教师权重；未覆盖旧 run；未干扰 `flatSlope454a`。
> 结论：**楼梯接近完成，但平地保持严重退化**——lab `.45/.6/1.0/1.2` 全 **6/6**；long `.45` **4/6**、`.6/1.0/1.2` **6/6**；但原 W1 严格平地门 **2/9**、步态 **6/15**（共同 5 工况仍 30/30）。W2.1 未完成，DAG2 不作候选。

## 1. 数据

- 学生 rollout：W2-BC2 alt3；lanes lab/long；vx .45/.6/1.0/1.2；300 episodes。
- 标签选择：approach/climb/top 全部 K1012 m20；top_stand 零标签；bc 标签同时记录。
- 教师查询：K1012 在 student 状态、K1012 history、student 上一步动作下；bc 在 student W1 观测上。
- 数据：
  - 成功：`data/w2_dag2_success_s701.pkl`，224 eps / 89,600 steps，199.6 MB，SHA256 `25754be1e7b872c866a286774db75bb162419de6ab0078f47a526f477ca132f8`。
  - 失败：`data/w2_dag2_fail_s701.pkl`，76 eps / 30,400 steps，67.7 MB，SHA256 `501e87c7edf75d61a4f5acea860c20999ae09a8feb6412100c3fc66e9c659ccd`。
- 学生 rollout 成功率 224/300（74.7%）；失败集中 `.45`（long）和部分 lab/long 中段。

## 2. 训练

- 初始化：`ckpt/w2_bc2_alt3_r01/model.pt`；estimator 冻结；100 epochs；batch 8192；lr 5e-4；seed 1301；swing-weight 0.5。
- 数据：W2-BC0 flat 重复 2 次 + W2-BC2 alt + alt45 + W2-DAG2 success + W2-DAG2 fail，`--data-weights 1 1 1 1 1 1`；实际约 **468k** steps。
- 最终 val：`val_mse` 0.000362，`val_raw_mse` 0.000453；hip RMSE 0.01369，thigh 0.02536，calf 0.02634，wheel 0.01698。
- checkpoint：`ckpt/w2_dag2_r01/model.pt` SHA256 `7aad5b3a93776f8dc143ea39a3d33eb5b959e4cdac421e872caf55b6cf8ac908`；ONNX `checks/w2_dag2_r01/export/policy.onnx` SHA256 `1641f6ef70a3a19eee3412abcace29a30367941155b2a39760cf329a7a29f332`。

## 3. 闭环评估

### 3.1 楼梯（6 seeds；no-settle；heading；FACTORY_STAND）
| lane | vx=.45 | vx=.6 | vx=1.0 | vx=1.2 |
|---|---:|---:|---:|---:|
| lab | **6/6** | **6/6** | **6/6** | **6/6** |
| long | **4/6** | **6/6** | **6/6** | **6/6** |

- 相比 alt3：lab `.45` 2/6→6/6；long `.45` 2/6→4/6；long `.6` 2/6→6/6；`.6+` 全 6/6。
- long `.45` 剩 2 个失败：seeds 0/1 在 x≈-2.18/-2.87、z≈1.44/1.09 的楼梯中上段跌倒。
- 学生自身零指令到顶（.45）：lab 6/6、long 4/6。

### 3.2 平地（严重退化）
- 共同 F160 平地 5 工况：**30/30**（直行/倒退/横移/转向/零速）。
- 原 W1 严格平地门：**2/9**，失败 `axes_tracking, axes_stop, straight, rolling, local_roll, stop, knee_x`；最大跟踪误差 vx **0.2064**（alt3 0.042）。
- 原 W1 步态门：**6/15**，失败 `vx_pos, vx_neg, wz_neg_02, wz_neg_03, wz_pos, wz_neg, mixed, mixed_pnp, mixed_xb`。
- 与 W2-BC0（9/9、13/15）相比，DAG2 的平地能力严重退化；共同 5 工况 30/30 不能代表原门通过。

## 4. 解释

- W2-DAG2 把 student 的 `.45` 和 long `.6` 楼梯问题基本解决：lab `.45` 6/6、long `.45` 4/6、`.6+` 全 6/6，说明“K1012 标签 + 学生状态 DAgger”对楼梯有效。
- 但训练数据中 stair/DAG2 比例过高、平地仅重复 2 次；student 的平地策略发生明显漂移（原严格门 2/9、步态 6/15、vx 跟踪误差 0.206）。
- 当前是“楼梯高分/平地崩”的极端组合；W2.1 的“保留平地能力”被严重违反，不能作为统一策略交付。
- 仍是单 Actor + 相对 yaw heading + 到顶 FACTORY_STAND 包装；完整过渡/停车未闭环。

## 5. 结论与下一步

- **W2-DAG2 未达标**：楼梯接近完成，但原平地门 2/9、步态 6/15；W2.1 未完成。
- 下一步（W2.1 继续，目标 active）：
  1. **平地保持优先**：需要 flat anchor/更大的 flat 权重/回放/正则，目标严格 9/9 与步态≥13/15；不能只看共同 5 工况。
  2. 再平衡 staİr/DAG2 数据比例，保留 DAG2 的 .45/long .6 收益；long `.45` 2 个中段失败继续诊断。
  3. W2-BC2 完整过渡/登顶恢复/停车；W2-DAG3/W2-PR；之后 W2.2 Critic/PPO。
- 当前 DAG2 数据/模型保留为“楼梯接近完成、平地被破坏”的证据。



## 6. flat 4x 后续（2026-12-23）

- 针对 DAG2 平地退化（2/9、6/15），把 W2-BC0 flat 从重复 2 次增加到 **4 次**（平地位比例约 59%），其余数据不变；100 epochs，seed 1401，init `w2_bc2_alt3_r01`。
- val：`val_mse` 0.000208，`val_raw_mse` 0.000267；hip RMSE 0.01122。
- checkpoint：`ckpt/w2_dag2_flat4_r01/model.pt` SHA256 `169b9e5f6b9ba0d8531429379db4aaf6ed91c52ac68c1d3d3f7ce16ac4918ac0`；ONNX `checks/w2_dag2_flat4_r01/export/policy.onnx` SHA256 `9b724579cec44b679fa701a6e06c514e96e4ec3862166090edef6c5307c3c62f`。
- 楼梯：**lab/long × .45/.6/1.0/1.2 全部 6/6**；学生自身零指令到顶 `.45` 也 **lab/long 6/6**（首次全速度/全 lane 上行成功）。
- 平地：共同 5 工况 30/30；但原 W1 严格平地门仍 **2/9**、步态 **7/15**、vx 跟踪误差 **0.206**；flat 4x 未恢复原平地门。
- 结论：flat 4x 把楼梯推到全 6/6，但**平地保持仍严重退化**；增加平地数据比例不足，需要 flat anchor/更强正则/回放或独立的平地保持约束。W2.1 未完成，flat4 不作候选。

## 7. Flat anchor 后续（2026-12-23）

- 在 flat4 基础上增加 **flat-anchor loss**：anchor 模型 `ckpt/w2_bc0_r01/model.pt`（W2-BC0 平地基线），weight 1.0，flat_anchor_ep=2400（前 4×600 平地 episodes）；其余数据不变；100 epochs，seed 1501，init `w2_bc2_alt3_r01`。
- val：`val_mse` 0.000110，`val_raw_mse` 0.000144；hip RMSE 0.00785。
- checkpoint：`ckpt/w2_dag2_anchor_r01/model.pt` SHA256 `74db826814007678eb0326f0dd7824fa2a09c5f22b3baa9f8df13151b740f050`；ONNX `checks/w2_dag2_anchor_r01/export/policy.onnx` SHA256 `9f096a8c117cc2bafac93620d4333460fc1db588817a2f7271058d2c0343cbeb`。
- 楼梯：lab `.45/.6/1.0/1.2` 全 **6/6**；long `.45` **5/6**、`.6` **5/6**、`1.0/1.2` **6/6**；自身零指令到顶 `.45` lab 6/6、long 5/6。
- 平地：共同 5 工况 30/30；原 W1 严格平地门仍 **2/9**；步态 **11/15**（flat4 为 7/15，W2-BC0 为 13/15）；vx 跟踪误差 **0.2039**。
- 结论：flat anchor 把步态从 7/15 提到 11/15，但严格门仍 2/9、vx 跟踪仍 0.204；**anchor 改善了步态，但没有恢复严格平地门**。W2.1 未完成，anchor 不作候选。

## 8. Freeze-frame 后续（失败）

- 为保护平地 frame 路径：以 `ckpt/w2_bc0_r01/model.pt` 初始化，`--freeze-frame --freeze-estimator`，仅训练 actor 第一层 estimator 残差列（19×512）；数据 flat4 + alt + alt45 + DAG2 success + fail；100 epochs，seed 1601。
- val：`val_mse` 0.01039，`val_raw_mse` 0.01464（远差于 flat4 0.00021 / anchor 0.00011）；说明只靠 19 个 extra columns 无法拟合 DAG2 的平地和楼梯目标。
- checkpoint：`ckpt/w2_dag2_freeze_r01/model.pt` SHA256 `906249ed6729ad931752f754d7713643f527eff1bee3f932898504d4f9a786ef`；ONNX `checks/w2_dag2_freeze_r01/export/policy.onnx` SHA256 `7177bd1fe824ebc0878367910666ae6d4ff649d92d3ca288875ed20bcb23f547`。
- 评估：平地直行/倒退/横移/转向 6/6，但 **零速 0/6**；楼梯 `.45/.6/1.0/1.2` 全部 **0/6**（共同平地 straight 等部分通过不能代表）。
- 结论：freeze-frame 过于受限，不能作为平地保持方案；需要更强 flat anchor/独立平地正则/回放或更好的结构，而非冻结 frame 路径。

## 9. Flat anchor weight=4.0 后续

- 同一 flat4 + DAG2 数据；flat-anchor weight 从 1.0 提高到 **4.0**；100 epochs，seed 1701，init `w2_bc2_alt3_r01`。
- val：`val_mse` 0.000073，`val_raw_mse` 0.000095；hip RMSE 0.00646。
- checkpoint：`ckpt/w2_dag2_anchor4_r01/model.pt` SHA256 `f3a61b11aedeb12331e1ce8028b82b59a2a68230abbcfb346be5ef4cbd32b2de`；ONNX `checks/w2_dag2_anchor4_r01/export/policy.onnx` SHA256 `ae355338dec5e390083daf808224f42cc45c4771f8f66b77b3b9cd69e5dde5aa`。
- 楼梯：lab `.45/.6/1.0/1.2` 全 **6/6**；long `.45` **6/6**、`.6` **5/6**、`1.0/1.2` **6/6**；自身零指令到顶 `.45` lab/long **6/6**。
- 平地：共同 30/30；原 W1 严格平地门仍 **2/9**；步态 **11/15**（`vx_pos, wz_neg_02, wz_pos, mixed` 失败）；vx 跟踪误差 **0.2266**（anchor 1.0 为 0.2039）。
- 结论：anchor weight 4.0 让 long `.45` 从 5/6→6/6，但严格平地门仍 2/9、vx 跟踪反而更差；**提高 anchor 权重不能恢复严格平地门**。需要从严格门的失败机制（vx 跟踪/axes_tracking 等）与平地数据/结构入手，而非继续加权重。

## 10. climb-only 后续（去除 approach 后平地恢复）

- 假设：DAG2 的 approach 学生状态 + K1012 标签是平地崩的原因；把 DAG2 数据中的 `phase=="approach"` 全部去掉，只保留 climb/top/top_stand（72,163 steps）。
- 数据：`data/w2_dag2_climb_s701.pkl`，300 eps / 72,163 steps，156.2 MB，SHA256 `205d3fb7b01f052190389ec6a946a0814d2d175f2150bf172f3804327bb9619f`。
- 训练：flat 4x + alt + alt45 + climb，flat-anchor weight 1.0，init `w2_bc2_alt3_r01`，100 epochs，seed 1801。
- val：`val_mse` 0.000100，`val_raw_mse` 0.000129；hip RMSE 0.00763。
- checkpoint：`ckpt/w2_dag2_climb_r01/model.pt` SHA256 `30bcf9b6552675c47fe4312a01817ace3184fd7119418f89a58e12d14219581b`；ONNX `checks/w2_dag2_climb_r01/export/policy.onnx` SHA256 `1678588a1f88fa8495c757ecc4eb5250d67efdba0e04719d5a0ebdfa33c53a`。
- 楼梯：lab `.45/.6/1.0/1.2` 全 **6/6**；long `.45` **4/6**、long `.6/1.0/1.2` **6/6**；自身零指令到顶 `.45` lab 6/6、long 4/6。
- 平地：共同 30/30；原 W1 严格平地门从 2/9 恢复到 **8/9**（仅 `axes_stop` 失败）；步态从 6/15 恢复到 **10/15**（`vx_pos, vy_neg_02, wz_neg_02, wz_neg_03, wz_pos` 失败）；vx 跟踪误差从 0.204 恢复到 **0.039**。
- 结论：**去除 DAG2 approach 状态后，平地保持大幅恢复，同时楼梯仍保持 lab 全 6/6、long .45 4/6、.6+ 6/6**；证实 DAG2 approach 标签是此前平地崩的主因。当前为“strict 8/9 + gait 10/15 + 楼梯接近完成”，仍低于 W2-BC0 的 9/9、13/15；W2.1 未完成，climb-only 不作候选。

## 11. climb-only + flat 6x（严格平地门恢复 9/9）

- 在 climb-only 基础上把 W2-BC0 flat 从 4 次增加到 **6 次**（flat_anchor_ep=3600），其余不变；100 epochs，seed 1901，init `w2_bc2_alt3_r01`。
- val：`val_mse` 0.000059，`val_raw_mse` 0.000075；hip RMSE 0.00587。
- checkpoint：`ckpt/w2_dag2_climb_flat6_r01/model.pt` SHA256 `a6d408ba9d11385325ce24ad5472df4b89c61f82ea9e9f895221851d7ac7cf5b`；ONNX `checks/w2_dag2_climb_flat6_r01/export/policy.onnx` SHA256 `7347a30bb9d5d4998778f23069efc8cab7364d66ae1bd581911745624de30ffb`。
- 楼梯：lab `.45/.6/1.0/1.2` 全 **6/6**；long `.45` **6/6**、`.6` **5/6**、`1.0/1.2` **6/6**；自身零指令到顶 `.45` lab/long **6/6**。
- 平地：共同 30/30；原 W1 严格平地门 **9/9（全部恢复）**；原 W1 步态门 **9/15**（失败 `vx_pos, vy_neg_02, wz_neg_02, wz_neg_03, wz_pos, wz_neg`）；vx 跟踪误差 **0.0394**。
- 结论：**严格平地门首次在楼梯训练后完全恢复 9/9**，同时楼梯 lab 全 6/6、long `.45` 6/6、long `.6` 5/6；但步态门降到 9/15（climb-only 10/15，BC0 13/15）——更多平地数据修复了严格门，却进一步损伤步态。W2.1 未完成，flat6 不作候选。

## 12. full-climb 后续（全去 approach 后楼梯失败）

- 假设进一步测试：把 alt/alt45/DAG2 的所有 approach 状态都去掉（full-climb），看平地/步态是否恢复、楼梯是否保留。
- 数据：`data/w2_dag2_fullclimb_s701.pkl`，676 eps / 176,072 steps（climb 35,893 / top 52,299 / top_stand 87,880），381.1 MB，SHA256 `7f82a72e001bd3f25a3e74a35a70f6e9f0995efaae2ac180360d3ca853be6ed7`。
- 训练：flat 6x + fullclimb，anchor 1.0，init `w2_bc2_alt3_r01`，100 epochs，seed 2001；val raw 0.000066，hip RMSE 0.00548。
- 评估：共同平地 30/30；**楼梯 lab/long × .45/.6/1.0/1.2 全部 0/6**；自身零指令到顶 0/6。
- 结论：把 alt/alt45 的 approach 也去掉后，学生失去起步/上行能力（楼梯 0/6）。说明 **alt/alt45 的 approach 状态是楼梯起步所需**；只有 DAG2 的 approach 是平地崩的主因（climb-only/flat6 保留 alt/alt45 approach 时楼梯正常、平地恢复）。当前 best 仍是 climb-flat6（严格 9/9、步态 9/15、楼梯 lab 全 6/6 / long `.45` 6/6 / `.6` 5/6）。

## 13. climb-only + flat 5x（平地步态 12/15，long 楼梯退化）

- 在 climb-only 基础上把 W2-BC0 flat 从 4 次增加到 **5 次**（flat_anchor_ep=3000），其余不变；100 epochs，seed 2101，init `w2_bc2_alt3_r01`。
- val：`val_mse` 0.000072，`val_raw_mse` 0.000092；hip RMSE 0.00651。
- checkpoint：`ckpt/w2_dag2_climb_flat5_r01/model.pt` SHA256 `9ed7029316d1afd3fb7532f3a070d58e99f73d51a70fb6598b580d9c493d5fa6`；ONNX `checks/w2_dag2_climb_flat5_r01/export/policy.onnx` SHA256 `2842d515c101505d0865b22d4e3cf09afb417d4d2482b7e40e8b454ef460f058`。
- 楼梯：lab `.45/.6/1.0/1.2` 全 **6/6**；long `.45` **1/6**、`.6` **4/6**、`1.0/1.2` **6/6**；自身零指令到顶 `.45` lab 6/6、long 2/6。
- 平地：共同 30/30；原 W1 严格平地门 **9/9**；原 W1 步态门 **12/15**（失败 `vx_pos, wz_neg_02, wz_neg_03`）；vx 0.0406。
- 对比：flat5 是全系列中**平地最好**（严格 9/9 + 步态 12/15，接近 BC0 13/15），但 long `.45` 从 flat6 的 6/6 掉到 1/6、long `.6` 5/6→4/6；flat6 则有 long `.45` 6/6 但步态 9/15。**平地与 long 楼梯存在此消彼长**。
- 结论：flat5 不作候选；当前 flat5（平地 12/15）与 flat6（long 楼梯 6/6）各有优劣；W2.1 未完成。下一步需合并 flat5 的平地优势与 flat6 的 long 楼梯优势（课程/数据混合/正则），同时保留严格 9/9。

## 14. flat5/flat6 单 Actor 权重插值（soup 50）

- 同一架构、同一冻结 estimator/init 的两个细调 student（flat5 与 flat6）做 actor 权重插值（α=0.5），得到单一 Actor（不是推理 ensemble）。插值脚本：`tools/w2_soup.py`。
- checkpoint：`ckpt/w2_soup_50/model.pt` SHA256 `6f42620ebccaf6206fcf3b9e3536b9117af4716c684eaded91e75b983bd85190`；ONNX `checks/w2_soup_50/export/policy.onnx` SHA256 `6aba503e865d80f0814e6e84e8168d1b1cdc11735854bce44c05dc7cda5550de`。
- 楼梯：**lab/long × .45/.6/1.0/1.2 全部 6/6**；自身零指令到顶 `.45` lab/long 6/6。
- 平地：共同 30/30；原 W1 严格平地门 **9/9**；原 W1 步态门 **10/15**（失败 `vx_pos, vy_neg_02, wz_neg_02, wz_neg_03, wz_pos`）；vx 0.0400。
- 结论：soup50 是当前**最佳平衡**：严格 9/9 + 楼梯全 6/6 + 步态 10/15；步态仍低于 BC0 13/15（flat5 的 12/15 更好但 long 楼梯崩）。仍为单一 Actor、无推理 ensemble、无地形标签路由；W2.1 未完成，soup50 不作候选。

## 15. soup25 / soup75 敏感性

- 同 flat5/flat6 的 α 插值：soup25（0.25 flat5 + 0.75 flat6）、soup50、soup75（0.75 flat5 + 0.25 flat6）。均为单一 Actor。
- soup25：严格 8/9（`axes_stop` 失败）、步态 10/15（`vx_pos, wz_neg_02, wz_pos, wz_neg, mixed_xb` 失败）、楼梯 lab 全 6/6、long `.45` 6/6、`.6` 5/6、1.0/1.2 6/6；checkpoint `ckpt/w2_soup_25/model.pt`、ONNX `checks/w2_soup_25/export/policy.onnx`。
- soup50：严格 9/9、步态 10/15、楼梯全 6/6（见 §14）。
- **soup75：严格 9/9、步态 12/15（仅 `vx_pos, wz_neg_02, wz_pos` 失败）、楼梯 lab/long × .45/.6/1.0/1.2 全 6/6、自身零指令到顶全 6/6**；vx 0.0403；checkpoint `ckpt/w2_soup_75/model.pt` SHA256 `e0cab68e2dc8e6e9ade69f5bedd1fa91fa92e58e3a6fd6d36728c3fde9bc3401`、ONNX `checks/w2_soup_75/export/policy.onnx` SHA256 `9040254257b6d64e3108e05c19c22f9cec41141f4eb1f34ba760b315c7a0d31c`。
- 结论：soup75 是当前**最佳平衡**：严格 9/9、步态 12/15、楼梯全 6/6；距步态目标 13/15 仅差 1 项。仍是单一 Actor、无推理 ensemble；W2.1 未完成，soup75 不作候选。

## 16. W2-BC0 + flat6 soup（失败）

- 测试把 W2-BC0（平地 9/9 + 步态 13/15）与 flat6（楼梯 6/6 + 步态 9/15）做 actor 权重插值（α=0.5 各半）。
- 结果：共同平地 30/30；但原 W1 严格平地门 **5/9**（`axes_tracking, axes_stop, zero, stop` 失败）、步态 **3/15**（12 项失败）、楼梯 **0/6**。
- 结论：W2-BC0 与 flat6 的 actor 权重相距过远，插值落到坏区域，不能作为合并方案；当前最佳仍是 **soup75（flat5+flat6）9/9 + 步态 12/15 + 楼梯全 6/6**。

## 17. soup75 的 BC0 混合 / 低 lr 微调（均失败）

- soup75 + W2-BC0 少量混合（BC0 weight 0.2）：严格平地门 7/9（`axes_tracking, zero` 失败）、步态 6/15、楼梯 0/6——即使只掺 20% BC0 也破坏楼梯。
- 进一步降到 BC0 weight 0.1：步态 9/15、楼梯仍 0/6（lab 仅 1.2 5/6，其余 0/6）；BC0 哪怕 10% 也破坏楼梯，BC0 混合路线彻底排除。
- soup75 低 lr 微调（flat5/climb 数据，20 epochs，lr 1e-4，anchor 1.0，seed 2201）：严格 7/9（`axes_tracking, axes_stop` 失败）、步态 10/15、楼梯 lab 全 6/6 但 long `.45` 4/6、`.6` 5/6——微调反而降低步态与 long 楼梯。
- 结论：soup75 的“严格 9/9 + 步态 12/15 + 楼梯全 6/6”仍是当前最佳；BC0 混合/低 lr 微调均破坏这个平衡；W2.1 未完成，soup75 不作候选。

## 18. flat5 + anchor 4.0（未优于 soup75）

- 在 flat5 训练中把 flat-anchor weight 从 1.0 提高到 4.0（climb 数据，100 epochs，seed 2301）。
- val raw 0.000070，hip RMSE 0.00567。
- 结果：严格平地门 **9/9**；步态 **11/15**（失败 `vx_pos, wz_neg_02, wz_pos, wz_neg`）；楼梯 lab 全 6/6、long `.45` 6/6、`.6` 4/6、1.0/1.2 6/6。
- 与 soup75（严格 9/9、步态 12/15、楼梯全 6/6）相比，anchor 4.0 的步态和 long `.6` 都更差；**soup75 仍是最佳**。

## 19. W2-DAG3（soup75 rollout，未优于 soup75）

- 用 soup75 学生采集 W2-DAG3：300 eps / 120,000 steps，300/300 成功，SHA256 `1d9bc92b09fc70c4fb5e28cb14a1b6286027829c51850a9180d832f1c3851f16`（`data/w2_dag3_success_s701.pkl`）。
- 训练：flat 5x + alt + alt45 + climb + DAG3，anchor 1.0，init soup75，100 epochs，seed 2401；val raw 0.000070，hip 0.00573。
- 结果：严格平地门 **7/9**（`axes_tracking, knee_x` 失败）；步态 **10/15**；楼梯 lab 全 6/6、long `.45` 5/6、`.6` 6/6、1.0/1.2 6/6。
- 与 soup75（9/9、12/15、楼梯全 6/6）相比，DAG3 的严格门、步态、long `.45` 都更差；**soup75 仍是最佳**。W2-DAG3 不作候选。

## 20. hard .5-command 平地数据（补数据后 soup75 微调，失败）

- 发现：W2-BC0 平地数据只有 16 个命令（vx 最大 .3、wz 最大 .4，**没有 .5 命令**），而 W1 步态门的 `vx_pos`/`wz_pos` 是 .5 命令；soup75 的步态失败恰是 `vx_pos`/`wz_pos`（另有 `wz_neg_02`）。
- 补采：用 W2-BC0 教师采集 hard .5 命令（vx/wz ±.5 及组合，18 个命令）300 eps / 49,500 steps，`data/w2_flat_hard_s701.pkl`。
- 训练：soup75 上低 lr 微调（flat 5x + hard + alt + alt45 + climb，30 epochs，lr 2e-4，anchor 1.0，seed 2501）。
- 结果：共同平地 30/30；严格平地门未测全（步态 **10/15**）；楼梯 lab `.45` **3/6**、long `.45` **3/6**（其余 6/6）——硬数据微调破坏了楼梯与步态。
- 结论：**补 .5 命令数据 + soup75 微调未改善**；soup75 仍是最佳（严格 9/9、步态 12/15、楼梯全 6/6）。补数据本身（300 eps）保留为后续课程/混合的素材，但当前不采用。

## 21. flat5 + hard .5-command 数据（从头训练，失败）

- 把 hard `.5` 命令 300 eps 从训练一开始加入 flat5（flat 5x + hard + alt + alt45 + climb，100 epochs，seed 2601），而非只在 soup75 上微调。
- 结果：严格平地门 **9/9**；步态 **11/15**（`vx_pos, vx_neg, wz_neg_02, wz_neg` 失败）；楼梯 lab `.45` **2/6**、long `.45` **2/6**（`.6/1.0/1.2` 仍 6/6）。
- 结论：从头加入 hard `.5` 命令数据也没有修复 `vx_pos`/`wz_pos`，且 `.45` 楼梯明显退化；soup75 仍是最佳（严格 9/9、步态 12/15、楼梯全 6/6）。hard 数据不再加入主训练。

## 22. soup75 完整过渡 / top_stand / stop 评估

- 新增评估：`tools/w2_eval_soup75_transition.py`，覆盖两种协议：
  - `settle 0.0 + stop 2.0 + stand False`（无 settle、到顶后 stop）
  - `settle 0.6 + stop 2.0 + stand True`（0.6s settle、到顶 FACTORY_STAND、stop）
- 每协议 lab/long × vx .45/.6/1.0/1.2 × 6 seeds。
- 结果：
  - `s0.0_stop2.0_standFalse`：lab/long × 全部速度 **96/96** 通过。
  - `s0.6_stop2.0_standTrue`：lab 全 6/6；long `.45` **5/6**、`.6/1.0/1.2` 6/6；合计 **95/96** 通过。
- 结论：soup75 的**完整过渡 / 到顶 stand / stop 已基本覆盖**（合计 191/192），仅 long `.45` 在 0.6s settle + stand 下 1 个失败。该结果不改变步态 12/15 的阻塞；W2.1 仍以步态 13/15 与 W2.2 Critic/PPO 为未完成项。


> **重要更正（s33）**：§20 的“W2 平地数据缺 `.5` 命令”是**误读 trial 名称**。实际 `vx_pos=[0.3,0,0]`、`wz_pos=[0,0,0.4]`、`wz_neg_02=[0,0,-0.2]`；W2 平地数据已包含这些命令（16 命令含 `.3/.4/.2`）。`.5` 是 `vx_pos_05`/`wz_neg_05`，不是 soup75 的 `vx_pos`/`wz_pos` 失败项。hard `.5` 数据实验（§20/§21）不作为“缺失数据修复”的证据，仅保留为负结果。soup75 的 `vx_pos`/`wz_pos` 失败是 `.3/.4` 命令上的步态差异，不是数据缺失。

## 23. gait-targeted 平地数据（flat5，未优于 soup75）

- 在更正 `.5` 误读后，回到 soup75 的真实失败命令：`vx_pos=[0.3,0,0]`、`wz_pos=[0,0,0.4]`、`wz_neg_02=[0,0,-0.2]`；过滤 W2 平地数据中包含这些命令的 episodes，得到 `data/w2_flat_gait_s701.pkl`（152 eps / 25,080 steps，53.8 MB）。
- 训练：flat 5x + gait-targeted + alt + alt45 + climb，100 epochs，anchor 1.0，init alt3，seed 2801。
- 结果：严格平地门 **7/9**（`axes_tracking, axes_stop` 失败）；步态 **12/15**（仍是 `vx_pos, wz_neg_02, wz_pos`）；楼梯 lab/long 全 6/6。
- 结论：gait-targeted 数据既没有修复 `vx_pos`/`wz_pos`，又破坏了严格平地门；**soup75 仍是最佳**（9/9、12/15、楼梯全 6/6）。该数据不再加入主训练。

## 24. soup75 其他地形泛化（未覆盖）

- 新增评估：`tools/w2_eval_soup75_terrain.py`，soup75 在 wide / flightB / flightC / stones（6 seeds × vx .45/.6/1.0/1.2）上的通过数。
- 结果：
  - **wide：0/6**（全速度）
  - **flightB：`.45` 0/6、`.6` 2/6、`1.0` 1/6、`1.2` 1/6**
  - **flightC：`.45` 1/6、`.6` 1/6、`1.0` 0/6、`1.2` 1/6**
  - **stones：0/6**（全速度）
- 结论：soup75 目前只对 lab/long 两类楼梯 + 平地有效；**wide/flightB/flightC/stones 基本 0–2/6**，不能称为全地形统一策略。W2.1 的“坡度/地形过渡”未覆盖；soup75 不作候选。W2.1 未完成。

## 25. K1012 m20 教师在 other terrain 上的能力（教师本身也有限）

- 新增评估：`tools/w2_eval_k1012_terrain.py`，K1012 m20（F160 teacher contract）在 wide/flightB/flightC/stones（vx .3/.45/.6，6 seeds，settle 0.6 + stand）。
- 结果：
  - **wide：0/6**（全速度）
  - **flightB：1/6**（全速度）
  - **flightC：`.3` 5/6、`.45` 5/6、`.6` 4/6**
  - **stones：0/6**（全速度）
- 结论：K1012 m20 教师本身也只对 flightC 部分有效；wide/flightB/stones 基本 0–1/6。因此 W2.1 的“全地形”不是仅靠学生训练能解决，教师侧也没有覆盖；需要补地形专用数据/教师，或明确 W2.1 范围仅 lab/long/flightC。soup75 的 wide/flightB/stones 0–2/6 与教师能力一致。

## 26. F160 冻结教师在其他地形（同样未覆盖）

- 新增评估：`tools/w2_eval_f160_terrain.py`，F160 冻结教师（`v453_speed1/freeze/F160`）在 wide/flightB/flightC/stones（vx .3/.45/.6，6 seeds，settle 0.6 + stand）。
- 结果：
  - **wide：0/6**（全速度）
  - **flightB：`.3` 1/6、`.45` 1/6、`.6` 0/6**
  - **flightC：`.3` 4/6、`.45` 4/6、`.6` 5/6**
  - **stones：0/6**（全速度）
- 结论：F160 冻结教师与 K1012 m20 几乎一致，**整个 F160 教师家族只对 flightC 部分有效**；wide/flightB/stones 均 0–1/6。W2.1 的“全地形”不是学生训练问题，教师侧也未覆盖；需要专用教师/数据，或明确范围（lab/long/flightC）。

## 27. flightC 数据（补 flightC 有效，但步态退化）

- 采集 K1012 教师 flightC：120 eps（92 成功 / 28 失败；`data/w2_fc_success_s701.pkl`、`data/w2_fc_fail_s701.pkl`）。
- 训练：soup75 init，flat 5x + alt + alt45 + climb + fc success + fail；100 epochs，seed 3001；val raw 0.000110。
- 结果：
  - flightC 从 0–1/6 提升到 **3–5/6**（`.45` 4/6、`.6` 3/6、`1.0` 5/6、`1.2` 4/6）。
  - 但严格平地门（未测全）与步态从 12/15 降到 **8/15**（`vx_pos, vx_neg, wz_neg_02, wz_neg_03, wz_pos, wz_neg, mixed`）；long `.45` 5/6。
  - wide/stones 仍 0/6。
- 结论：flightC 数据能补 flightC，但破坏步态；soup75 仍是当前最佳平衡（9/9、12/15、楼梯全 6/6）。W2.1 未完成。


> **s40 更正**：`stones` 的 0/6 是**harness artifact**：`world.py` 中 `TOPS["stones"]["x_min"]=None`，`run_stair` 的 `x_ok = xyz1[0] > x_min if x_min is not None else False` 恒为 `False`，`success = x_ok and y_ok and z_ok` 因此 stones 永远不可能成功。**stones 的 0/6 无效，不代表学生/教师能力**；wide/flightB/flightC 的 0–2/6 是真实结果。后续需为 stones 单独定义成功判据（y/z/top_h）后再评估。

## 28. stones 的 y/z 判据复核（仍不是有效判据）

- 为 stones 改用 `y_ok and z_ok`（忽略 x_min）：soup75 与 K1012 均 0/6。
- 细看 soup75 vx .45：y1=4.28–4.43（起点 y0=0，石块带 yc=3.0±0.5），z1=0.62–0.67（top_h .30 之上）；`z_ok=True`，但 `y_ok=False`——机器人**越过**石块带，停在 y≈4.3。drive=8.0 对 stones 过长。
- 结论：stones 的 0/6 既不是“x_min=None”单独造成，也不是“不会爬”；是 **stones 场景协议（8s drive、top 判据）不匹配**：机器人已爬上石块（z 0.62–0.67）并穿过 y 带。需要专门的 stones 协议/判据（在石块带内检查 z/接触，而不是终点 y）；当前 stones 结果仍不可作为能力结论。

## 29. stones drive 扫描（5.5–6.5s 时 6/6，原 8s 是过冲）

- 为 stones 做 drive 扫描（vx .45，6 seeds，y/z 判据）：soup75 与 K1012 在 **drive 5.5/6.0/6.5s 均 6/6**；drive 8.0s（之前用的）为 0/6（机器人越过 y 带）。
- 结果：stones 并非“不会爬”；在 5.5–6.5s 时机器人正好处于石块带内（z 升高、y 在带内），soup75 与教师都 **6/6**。
- 结论：**stones 之前 0/6 是 drive/判据的 harness artifact**；修正协议后 stones 覆盖，教师与学生一致。stones 不再是缺口；剩余真实地形缺口是 wide/flightB/flightC。

## 30. wide drive 扫描（9.0–10.0s 时 6/6，原 6.1s 过短）

- wide 的 x0=1.5、top x_min=5.15、vx .45 → 6.1s 只能走 ~2.7m，**到不了 x_min**；原 6.1s 的 0/6 是 drive 太短的 artifact。
- 扫描（vx .45，6 seeds）：soup75 `6.1/7.0s` 0/6、`8.0s` 2/6、`9.0/10.0s` **6/6**；K1012 `6.1/7.0s` 0/6、`8.0/9.0/10.0s` **6/6**。
- 结论：**wide 覆盖**（9.0s 时教师与学生 6/6）；之前 wide 0/6 撤回。剩余真实缺口缩小为 **flightB（1/6）与 flightC（学生 0–1/6，教师 4–5/6）**。

## 31. flightB/flightC 失败分析（跌倒，不是 drive artifact）

- 逐行检查 flightB/flightC：多数失败是 **`fall=True`（min_upright < .53）**，发生在 gap/ramp；x_ok 多数为 True；并非 stones/wide 那种 drive 过短。
- soup75 flightB 1/6：`x_ok True`、`y/z_ok` 部分 True 但 `fall=True`；flightC 0–1/6 同样跌倒。
- K1012：flightB 1/6（同样跌倒）；flightC 4–5/6（`fall=False`, min_up .91）——教师 flightC 明显强于学生。
- 结论：flightB/flightC 是真实能力缺口（gap/ramp 跌倒），不是 harness artifact；flightB 教师本身也只有 1/6；flightC 需把飞行/楼梯数据以不破坏步态的方式加入（直接加入导致 gait 8/15）。
- 当前 soup75 仍最佳（9/9、12/15、lab/long 6/6、stones/wide 6/6）；W2.1 未完成。

## 32. flightC 低 lr 微调（仍失败）

- soup75 init，flightC 数据 + flat 5x + alt + alt45 + climb，20 epochs，lr 5e-5，seed 3101。
- 结果：严格平地门（未测全）、步态 **10/15**（`vx_pos, vx_neg, wz_neg_02, wz_pos, mixed_pnp`）；lab 全 6/6，但 long `.45` **3/6**、`.6` **3/6**、`1.0/1.2` 6/6。
- 结论：低 lr/短微调也没有保住 long 楼梯（.45/.6 3/6）；soup75 仍最佳（9/9、12/15、lab/long 6/6）。flightC 数据不再加入主训练。

## 33. soup80/85/90/95（提高 flat5 权重，步态未改善）

- 在 soup75 基础上继续提高 flat5 权重（α=0.80/0.85/0.90/0.95）；评估 85/90。
- soup85：lab/long 全 6/6；步态 **10/15**（`vx_pos, wz_neg_02, wz_neg_03, wz_pos, wz_neg`）。
- soup90：lab 全 6/6、long `.45` 5/6；步态 **11/15**（`vx_pos, wz_neg_02, wz_pos, wz_neg`）。
- 对比 soup75（12/15）：提高 flat5 权重未改善步态，反而降到 10–11/15。soup75 仍最佳；W2.1 未完成。

## 34. 误抬腿 / 零速蠕行专项统计（soup75 vs W2-BC0）

- 数据：`reports/w2_1/flat_misraise_stats.json`，从 `strict_flat.json` 的每个轴/zero 记录提取 `knee_pct`、`end_speed`、`brake_drift`、`wheel_z_span`、`wheel_peak_m`。
- 结论：
  - **误抬腿**：soup75 与 W2-BC0 的 `knee_pct_max` 全为 **0.0**（无膝部误抬腿）；`wheel_peak_m` 两者相近（0.011–0.035m）。
  - **零速蠕行/刹车漂移**：soup75 的 `end_speed` 在 vy/wz 轴为 0.016–0.019（W2-BC0 0.0035–0.0097），`brake_drift` 为 0.058–0.067（BC0 0.022–0.039）——**soup75 的停车/零速蠕行明显差于 W2-BC0**；`zero` 轴 end_speed 0.0022 vs 0.0008。
  - **wheel_z_span**：soup75 在 wz 轴 0.0305（BC0 0.0154），轮部上下运动更大。
- 结论：无膝部误抬腿，但零速蠕行/刹车漂移是 soup75 相对 W2-BC0 的新增退化；属于步态/停机质量问题，需专项修复。

## 35. 零速/stop 数据微调（未改善 creep，步态降到 9/15）

- 过滤 W2 平地数据中 `cmd==0` 的状态得 `data/w2_flat_zero_s701.pkl`（600 eps / 24,349 steps）；soup75 init，flat 5x + zero + alt + alt45 + climb，30 epochs，lr 1e-4，seed 3201。
- 结果：lab/long 全 6/6；步态 **9/15**（`vx_pos, vy_neg_02, wz_neg_02, wz_neg_03, wz_pos, wz_neg`）；`zero` end_speed 0.00212（soup75 0.00223），brake_drift 0.00643（soup75 0.00678）——**零速 creep 未改善**，vy_neg 仍 0.01966/0.06941。
- 结论：零速数据微调未修复 creep，且步态退化；soup75 仍最佳（9/9、12/15、lab/long 6/6）。零速 creep 仍是 soup75 相对 W2-BC0 的退化项。

## 36. flat5 `--swing-weight 0.0`（步态降为 10/15）

- 同 flat5 数据，仅把 `--swing-weight` 从 0.5 改为 0.0（100 epochs，seed 3301）。
- 结果：严格平地门（未测全）、步态 **10/15**（`vx_pos, vy_neg_02, wz_neg_02, wz_neg_03, wz_neg`）；lab 全 6/6、long `.45` 6/6、`.6` 5/6、1.0/1.2 6/6。
- 对比 flat5（swing 0.5）：步态 12/15。**swing-weight 0.5 是必要的**，去掉后步态降 2 项；soup75 仍最佳。

## 37. PPO/Critic 可行性检查（技术可加载，但不作候选）

- 用 W1 `tools/ppo_flat.py` 加载 soup75，1 iteration / 2 envs / 10 steps（W1 平地环境）：
  - 成功加载 soup75 的 actor/critic/estimator；`PPO 1` 输出 reward -0.0031、track 0.0041、tilt 0.2939、critic_loss 0.0（warmup 内）。
  - 说明 **PPO/Critic 链路技术上可运行**，soup75 的 checkpoint 可被 W1 PPO 框架加载。
- 但：这不是 W2.2 的 Critic 预训练/PPO；critic 未训练（warmup），环境是 W1 flat；soup75 的 gait 12/15、flightB/C、creep 未解决，**不具备 W2.2 候选条件**。W2.1 未完成。

## 38. PPO 60 iters（W1 flat 环境，gait 降到 9/15）

- W1 `tools/ppo_flat.py` 从 soup75 初始化，60 iters / 4 envs / 21 steps，W1 flat 环境；critic 已训练（critic_loss 0.24），actor 也被更新。
- 结果：stairs lab/long 全 6/6；步态 **9/15**（`vx_pos, vx_neg, wz_neg_02, wz_neg_03, wz_pos, mixed_xb`）；soup75 为 12/15。
- 结论：60 步 PPO（W1 flat）已能更新 critic，但 actor 步态下降；这不是 W2.2 的正式 Critic 预训练/PPO，不能作为候选。soup75 仍最佳（9/9、12/15、lab/long 6/6）。

## 39. flat 10x（步态 10/15，未改善）

- 把 W2-BC0 flat 从 5x 提高到 10 次（flat 约 83%），其余 alt/alt45/climb 不变；100 epochs，seed 3401，init alt3。
- 结果：lab/long 全 6/6；步态 **10/15**（`vx_pos, wz_neg_02, wz_neg_03, wz_neg, mixed_xb`）；严格门（未测全）。
- 对比 flat5（5x，12/15）与 flat6（6x，9/15）：继续加平地没有改善步态；soup75 仍最佳（9/9、12/15、lab/long 6/6）。

## 40. 第二仿真器（W1 eval_vx11/multicap_eval_mj）检查

- 在 W1 `eval_vx11/mj/multicap_eval_mj.py`（W1 的 MuJoCo 场景/资产，独立于 W2 的 `world_f160`）上运行 soup75，`--suite quick`。
- 结果：`obst_fwd` **2/2**、`rc_climb` **4/4** 通过；但 `stairs_fwd` **0/2**（fall=True，dx 4.96/1.11）、`down_fwd` **0/2**（fall=True）——在第二仿真器的楼梯/下行上跌倒。
- 结论：soup75 的楼梯能力不是跨仿真器成立；W2.1 的“双仿真器”验收未通过。W2.1 未完成，soup75 不作候选。

## 41. 第二仿真器 stairs/down 0/2 的几何原因

- W1 `multicap_eval_mj` 的 stairs_up：`N=9, TREAD=0.295, HEIGHT=0.20, FIRST=1.3` → 顶层 **1.8m**；W2 的 long 楼梯顶层 **1.35m**（9 级，较低）。
- soup75 在 W2 long 全 6/6，但在 W1 第二仿真器的 1.8m 楼梯 0/2、down 0/2——第二仿真的楼梯高度超出 W2 训练分布（1.35m），是几何/分布差异，不仅是“物理引擎不同”。
- 结论：双仿真器要过，需要把更高楼梯（1.8m）纳入统一数据/课程；当前 soup75 的双仿真器 stairs/down 0/2 是真实缺口。

## 42. K1012 教师在第二仿真器的结果（同样 stairs/down 0/2）

- K1012 m20 在 W1 `multicap_eval_mj --suite quick` 上：flat_fwd 2/2、flat_vy_p04 0/2、flat_wz_p05 0/2、rough_fwd 2/2、obst_fwd 2/2、**stairs_fwd 0/2、down_fwd 0/2**、rc_climb 4/4。
- 与 soup75（flat 全 2/2、stairs/down 0/2）相比：K1012 教师在第二仿真器的 **1.8m 楼梯/下行也 0/2**；soup75 的 0/2 与教师能力一致。
- 结论：1.8m 楼梯超出 F160/K1012 教师训练域；要让双仿真器通过，必须先解决教师/数据对 1.8m 楼梯的覆盖，不是只改学生。W2.1 未完成。

## 43. Critic-only PPO 60（actor-lr 0，critic 可训练且保留 soup75）

- W1 `ppo_flat.py` 从 soup75 初始化，60 iters / 4 envs / 21 steps，`--actor-lr 0.0`（actor 冻结，仅 critic 训练），W1 flat 环境。
- 结果：critic 已训练（critic_loss 0.16）；actor 不变，stairs lab/long 全 6/6，步态 **12/15**（与 soup75 相同：`vx_pos, wz_neg_02, wz_pos`）。
- 结论：**critic 可以在 actor 冻结下独立训练并保留 soup75**（W2.2 的 Critic 预训练可行）；但这是 W1 flat 环境，尚未在 W2 楼梯/地形上做 critic 预训练；W2.2 仍未建立。W2.1 未完成。

## 44. flightC top-only（首次达到 gait 13/15）

- 把 flightC 数据去掉 approach（只留 top/top_stand，`data/w2_fc_top_s701.pkl`，120 eps / 34,034 steps），加入 soup75（100 epochs，seed 3501）。
- 结果：**步态 13/15**（`vx_pos, wz_neg_02` 失败；`wz_pos` 修复）；lab 全 6/6；long `.45` 4/6、`.6` 4/6、1.0/1.2 6/6；**严格平地门 8/9**（`axes_tracking` 失败，vx 0.0685）。
- 结论：这是**首次达到 gait 13/15**（W2.1 的目标）——flightC top-only 数据在不带 approach 的情况下修复了 `wz_pos`；但代价是 long `.45/.6` 降到 4/6、严格门 8/9。soup75 仍是“严格 9/9 + long 6/6”的最佳；fc_top 是“步态 13/15”的新候选，但未达统一候选条件。W2.1 未完成。

## 45. soup75 + fc_top 权重插值（50/50，未合并成功）

- 把 soup75（9/9、12/15、long 6/6）与 fc_top（8/9、13/15、long 4/6）做 actor 权重插值（α=0.5）。
- 结果：lab/long 全 6/6；严格平地门 **8/9**（`axes_stop` 失败）；步态 **10/15**（`vx_pos, vx_neg, wz_pos, mixed_pnp, mixed_npp`）；vx 0.0448。
- 结论：权重插值未能合并两者的优势（步态 10/15、严格 8/9）；soup75 与 fc_top 各有短板，不能靠插值同时满足。当前 soup75（9/9、12/15、long 6/6）仍是平衡最佳；fc_top 保持 gait 13/15 的单独结果。

## 46. fc_top 作为 init + soup75 数据微调（未保住 13/15）

- 以 fc_top（8/9、13/15）为 init，再用 soup75 数据（flat 5x + alt + alt45 + climb，无 flightC）微调 30 epochs，lr 1e-4，seed 3601。
- 结果：严格平地门 **7/9**（`axes_tracking, axes_stop`）；步态 **11/15**（`vx_pos, wz_neg_02, wz_neg_03, mixed`）；lab 全 6/6、long `.45` 5/6、long `.6/1.0/1.2` 6/6。
- 结论：再接 soup75 数据没有保住 fc_top 的 13/15（降到 11/15），严格门也降到 7/9；soup75（9/9、12/15、long 6/6）仍最佳，fc_top（8/9、13/15、long 4/6）仍是独立结果。

## 47. soup75+fc_top + climb 2x（long 仍未恢复、gait 11/15）

- soup75 + flightC top-only + climb 数据 2 次（100 epochs，seed 3701）。
- 结果：lab 全 6/6；long `.45` 4/6、`.6` 5/6、1.0/1.2 6/6；步态 **11/15**（`vx_pos, vx_neg, wz_neg_02, wz_pos`）；vx 0.0509、wz 0.222。
- 结论：把 climb 加权到 2x 也没有恢复 fc_top 的 long，且步态 11/15。soup75（9/9、12/15、long 6/6）仍最佳；fc_top（8/9、13/15、long 4/6）仍是单独的 gait 13/15 结果，合并未成功。

## 48. flightC top-only 去掉 top_stand（gait 11/15）

- 只用 flightC 的 `phase==top`（无 approach、无 top_stand，120 eps / 20,626 steps），soup75 init，100 epochs，seed 3801。
- 结果：lab 全 6/6；long `.45` 5/6、`.6/1.0/1.2` 6/6；步态 **11/15**（`vx_pos, wz_neg_02, wz_neg_03, wz_pos`）。
- 对比 fc_top（top+top_stand）：步态 13/15。**top_stand（登顶静止）是 fc_top 13/15 的关键部分**；去掉后步态降到 11/15。soup75（9/9、12/15、long 6/6）仍最佳。

## 49. soup75+fc_top + climb 3x（long 恢复 6/6，但 strict 7/9）

- soup75 + flightC top-only + climb 数据 3 次（100 epochs，seed 3901）。
- 结果：lab/long 全 6/6；步态 **12/15**（`vx_pos, vx_neg, wz_neg_02`）；严格平地门 **7/9**（`axes_tracking, axes_stop` 失败）。
- 结论：climb 3x 把 long 恢复到 6/6，但 fc_top 的 13/15 掉回 12/15，严格门降到 7/9。soup75（9/9、12/15、long 6/6）仍是最佳；fc_top（8/9、13/15、long 4/6）仍是单独的 13/15 结果。合并未成功。

## 50. soup75+fc_top + flat anchor 4.0（gait 11/15）

- soup75 + flightC top-only，flat anchor weight 从 1.0 提高到 4.0（100 epochs，seed 4001）。
- 结果：lab 全 6/6；long `.45` 5/6、`.6/1.0/1.2` 6/6；步态 **11/15**（`vx_pos, vy_neg_02, wz_neg_02, wz_neg`）。
- 结论：提高 flat anchor 没有保住 fc_top 的 13/15，步态 11/15；soup75（9/9、12/15、long 6/6）仍最佳，fc_top（8/9、13/15、long 4/6）仍是单独的 13/15 结果。

## 51. soup75+fc_top+climb 3x + anchor 4.0（gait 12/15，long .6 3/6）

- climb 3x + flat anchor 4.0（100 epochs，seed 4101）。
- 结果：lab 全 6/6；long `.45` 4/6、`.6` 3/6、1.0/1.2 6/6；步态 **12/15**（`vx_pos, wz_neg_02, wz_neg`）；严格平地门 **8/9**（`axes_tracking` 失败，vx 0.0415）。
- 结论：climb3x+anchor4 仍未取得 fc_top 的 13/15 与 soup75 的 strict 9/9/long 6/6；soup75 仍是最佳（9/9、12/15、long 6/6）。合并未成功，W2.1 未完成。

## 52. soup75+fc_top 权重插值 α=0.25/0.75（均未合并）

- α=0.25（fc_top 25%）：lab/long 全 6/6；步态 **9/15**（`vx_pos, wz_neg_02, wz_neg_03, wz_pos, wz_neg, mixed_pnp`）。
- α=0.75（fc_top 75%）：lab 全 6/6；long `.45` 5/6、`.6` 5/6；步态 **9/15**（`vx_pos, vx_neg, wz_neg_02, wz_pos, mixed_pnp, mixed_npp`）。
- 加上 α=0.50（8/9、10/15）：**soup75 与 fc_top 的权重插值在整个区间都未合并**（9–10/15、strict 8/9）；soup75（9/9、12/15、long 6/6）仍最佳，fc_top 13/15 仍是单独结果。

## 53. fc_top init + 仅 climb/approach/alt45（训练发散）

- fc_top init，仅用 climb + approachalt + alt45 数据（无 flat 5x）微调 30 epochs，lr 1e-4，seed 4201。
- 结果：val 0.161、RMSE thigh 0.589 / calf 0.924——**训练发散/严重失配**（缺 flat 数据导致 anchor/flat 分布崩坏）；未导出、未作评估。
- 结论：不能只在 climb 数据上微调 fc_top；flat 数据必须保留。合并路线仍失败；soup75（9/9、12/15、long 6/6）仍最佳。

## 54. soup75 + 仅 flightC top_stand（gait 9/15）

- 只用 flightC 的 `phase==top_stand`（120 eps / 13,408 steps），soup75 init，100 epochs，seed 4301。
- 结果：lab 全 6/6；long `.45` 5/6、`.6` 5/6、1.0/1.2 6/6；步态 **9/15**（`vx_pos, vx_neg, wz_neg_02, wz_neg_03, wz_pos, wz_neg`）。
- 对比：fc_top（top+top_stand）13/15、fct_top2（仅 top）11/15、fct_stand（仅 top_stand）9/15。**top 与 top_stand 两者都需要**才能得到 13/15；单独任一无用。soup75 仍最佳。

## 55. fc_top init + 仅 flat（30 epochs）：楼梯全 0/6

- fc_top init，仅用 W2-BC0 flat 5x 微调 30 epochs，lr 1e-4，seed 4401。
- 结果：flat 全 6/6；**lab/long 全 0/6**（楼梯完全丢失）；步态 **12/15**（`vx_pos, wz_neg_02, wz_pos`）；vx 0.0439。
- 结论：仅用 flat 微调 fc_top 会抹掉楼梯能力（0/6）；不能只补 flat 来修 strict。合并路线仍失败；soup75 仍是最佳（9/9、12/15、long 6/6）。

## 56. soup75+fc_top 低 lr（2.5e-4，100 epochs）：gait 11/15

- 数据同 fc_top，lr 从 5e-4 降到 2.5e-4（100 epochs，seed 4501）。
- 结果：lab 全 6/6；long `.45` 5/6、`.6` 4/6、1.0/1.2 6/6；步态 **11/15**（`vx_pos, vx_neg, wz_neg_02, wz_pos`）。
- 结论：降低 lr 也没有保住/改善 fc_top 的 13/15；soup75（9/9、12/15、long 6/6）仍最佳，fc_top（8/9、13/15、long 4/6）仍是单独的 13/15 结果。

## 57. 复现命令

```bash
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_collect_dagger.py --student-onnx /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_bc2_alt3_r01/export/policy.onnx --episodes 300 --lanes lab,long --speeds 0.45,0.6,1.0,1.2 --label-mode k1012 --out-success data/w2_dag2_success_s701.pkl --out-fail data/w2_dag2_fail_s701.pkl
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01
# W2-DAG2 (flat 2x)
/home/robot/IsaacLab/.venv/bin/python tools/train_bc.py --data /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/data/w2_bc0_flat_s701.pkl /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/data/w2_bc0_flat_s701.pkl /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/data/w2_bc2_approachalt_s701.pkl /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/data/w2_bc2_alt45_s701.pkl /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/data/w2_dag2_success_s701.pkl /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/data/w2_dag2_fail_s701.pkl --data-weights 1 1 1 1 1 1 --epochs 100 --batch 8192 --lr 5e-4 --seed 1301 --threads 12 --init /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_bc2_alt3_r01/model.pt --freeze-estimator --swing-weight 0.5 --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_dag2_r01
# flat4 follow-up
/home/robot/IsaacLab/.venv/bin/python tools/train_bc.py --data /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/data/w2_bc0_flat_s701.pkl /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/data/w2_bc0_flat_s701.pkl /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/data/w2_bc0_flat_s701.pkl /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/data/w2_bc0_flat_s701.pkl /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/data/w2_bc2_approachalt_s701.pkl /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/data/w2_bc2_alt45_s701.pkl /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/data/w2_dag2_success_s701.pkl /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/data/w2_dag2_fail_s701.pkl --data-weights 1 1 1 1 1 1 1 1 --epochs 100 --batch 8192 --lr 5e-4 --seed 1401 --threads 12 --init /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_bc2_alt3_r01/model.pt --freeze-estimator --swing-weight 0.5 --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_dag2_flat4_r01
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/vx11stack
HIM_RSL_PATH=/home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/rsl_vx11 /home/robot/IsaacLab/.venv/bin/python export_onnx.py --ckpt /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_dag2_r01/model.pt --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_dag2_r01/export
HIM_RSL_PATH=/home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/rsl_vx11 /home/robot/IsaacLab/.venv/bin/python export_onnx.py --ckpt /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_dag2_flat4_r01/model.pt --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_dag2_flat4_r01/export
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_dag2.py
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_dag2_flat4.py
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/evaluate_candidate.py --onnx /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_dag2_r01/export/policy.onnx --name w2_dag2_r01
/home/robot/IsaacLab/.venv/bin/python tools/evaluate_candidate.py --onnx /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_dag2_flat4_r01/export/policy.onnx --name w2_dag2_flat4_r01
# flat anchor follow-up
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/train_bc_w2.py --data data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc2_approachalt_s701.pkl data/w2_bc2_alt45_s701.pkl data/w2_dag2_success_s701.pkl data/w2_dag2_fail_s701.pkl --data-weights 1 1 1 1 1 1 1 1 --epochs 100 --batch 8192 --lr 5e-4 --seed 1501 --threads 12 --init ckpt/w2_bc2_alt3_r01/model.pt --freeze-estimator --swing-weight 0.5 --flat-anchor-ckpt ckpt/w2_bc0_r01/model.pt --flat-anchor-weight 1.0 --flat-anchor-ep 2400 --out ckpt/w2_dag2_anchor_r01
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/vx11stack
HIM_RSL_PATH=/home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/rsl_vx11 /home/robot/IsaacLab/.venv/bin/python export_onnx.py --ckpt /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_dag2_anchor_r01/model.pt --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_dag2_anchor_r01/export
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_dag2_anchor.py
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/evaluate_candidate.py --onnx /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_dag2_anchor_r01/export/policy.onnx --name w2_dag2_anchor_r01
# freeze-frame negative experiment
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/train_bc.py --data /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/data/w2_bc0_flat_s701.pkl /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/data/w2_bc0_flat_s701.pkl /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/data/w2_bc0_flat_s701.pkl /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/data/w2_bc0_flat_s701.pkl /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/data/w2_bc2_approachalt_s701.pkl /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/data/w2_bc2_alt45_s701.pkl /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/data/w2_dag2_success_s701.pkl /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/data/w2_dag2_fail_s701.pkl --data-weights 1 1 1 1 1 1 1 1 --epochs 100 --batch 8192 --lr 5e-4 --seed 1601 --threads 12 --init /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_bc0_r01/model.pt --freeze-estimator --freeze-frame --swing-weight 0.5 --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_dag2_freeze_r01
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/vx11stack
HIM_RSL_PATH=/home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/rsl_vx11 /home/robot/IsaacLab/.venv/bin/python export_onnx.py --ckpt /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_dag2_freeze_r01/model.pt --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_dag2_freeze_r01/export
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_dag2_freeze.py
# anchor weight 4.0
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/train_bc_w2.py --data data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc2_approachalt_s701.pkl data/w2_bc2_alt45_s701.pkl data/w2_dag2_success_s701.pkl data/w2_dag2_fail_s701.pkl --data-weights 1 1 1 1 1 1 1 1 --epochs 100 --batch 8192 --lr 5e-4 --seed 1701 --threads 12 --init ckpt/w2_bc2_alt3_r01/model.pt --freeze-estimator --swing-weight 0.5 --flat-anchor-ckpt ckpt/w2_bc0_r01/model.pt --flat-anchor-weight 4.0 --flat-anchor-ep 2400 --out ckpt/w2_dag2_anchor4_r01
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/vx11stack
HIM_RSL_PATH=/home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/rsl_vx11 /home/robot/IsaacLab/.venv/bin/python export_onnx.py --ckpt /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_dag2_anchor4_r01/model.pt --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_dag2_anchor4_r01/export
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_dag2_anchor4.py
# climb-only
/home/robot/IsaacLab/.venv/bin/python tools/w2_build_dag2_climb.py
/home/robot/IsaacLab/.venv/bin/python tools/train_bc_w2.py --data data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc2_approachalt_s701.pkl data/w2_bc2_alt45_s701.pkl data/w2_dag2_climb_s701.pkl --data-weights 1 1 1 1 1 1 1 --epochs 100 --batch 8192 --lr 5e-4 --seed 1801 --threads 12 --init ckpt/w2_bc2_alt3_r01/model.pt --freeze-estimator --swing-weight 0.5 --flat-anchor-ckpt ckpt/w2_bc0_r01/model.pt --flat-anchor-weight 1.0 --flat-anchor-ep 2400 --out ckpt/w2_dag2_climb_r01
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/vx11stack
HIM_RSL_PATH=/home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/rsl_vx11 /home/robot/IsaacLab/.venv/bin/python export_onnx.py --ckpt /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_dag2_climb_r01/model.pt --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_dag2_climb_r01/export
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_dag2_climb.py
# climb-only + flat 6x
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/train_bc_w2.py --data data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc2_approachalt_s701.pkl data/w2_bc2_alt45_s701.pkl data/w2_dag2_climb_s701.pkl --data-weights 1 1 1 1 1 1 1 1 1 --epochs 100 --batch 8192 --lr 5e-4 --seed 1901 --threads 12 --init ckpt/w2_bc2_alt3_r01/model.pt --freeze-estimator --swing-weight 0.5 --flat-anchor-ckpt ckpt/w2_bc0_r01/model.pt --flat-anchor-weight 1.0 --flat-anchor-ep 3600 --out ckpt/w2_dag2_climb_flat6_r01
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/vx11stack
HIM_RSL_PATH=/home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/rsl_vx11 /home/robot/IsaacLab/.venv/bin/python export_onnx.py --ckpt /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_dag2_climb_flat6_r01/model.pt --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_dag2_climb_flat6_r01/export
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_dag2_climb_flat6.py
# full-climb
/home/robot/IsaacLab/.venv/bin/python tools/w2_build_fullclimb.py
/home/robot/IsaacLab/.venv/bin/python tools/train_bc_w2.py --data data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_dag2_fullclimb_s701.pkl --data-weights 1 1 1 1 1 1 1 --epochs 100 --batch 8192 --lr 5e-4 --seed 2001 --threads 12 --init ckpt/w2_bc2_alt3_r01/model.pt --freeze-estimator --swing-weight 0.5 --flat-anchor-ckpt ckpt/w2_bc0_r01/model.pt --flat-anchor-weight 1.0 --flat-anchor-ep 3600 --out ckpt/w2_dag2_fullclimb_r01
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/vx11stack
HIM_RSL_PATH=/home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/rsl_vx11 /home/robot/IsaacLab/.venv/bin/python export_onnx.py --ckpt /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_dag2_fullclimb_r01/model.pt --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_dag2_fullclimb_r01/export
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_dag2_fullclimb.py
# climb-only + flat 5x
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/train_bc_w2.py --data data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc2_approachalt_s701.pkl data/w2_bc2_alt45_s701.pkl data/w2_dag2_climb_s701.pkl --data-weights 1 1 1 1 1 1 1 1 --epochs 100 --batch 8192 --lr 5e-4 --seed 2101 --threads 12 --init ckpt/w2_bc2_alt3_r01/model.pt --freeze-estimator --swing-weight 0.5 --flat-anchor-ckpt ckpt/w2_bc0_r01/model.pt --flat-anchor-weight 1.0 --flat-anchor-ep 3000 --out ckpt/w2_dag2_climb_flat5_r01
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/vx11stack
HIM_RSL_PATH=/home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/rsl_vx11 /home/robot/IsaacLab/.venv/bin/python export_onnx.py --ckpt /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_dag2_climb_flat5_r01/model.pt --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_dag2_climb_flat5_r01/export
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_dag2_climb_flat5.py
# single-actor weight soup (flat5/flat6)
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_soup.py
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/vx11stack
HIM_RSL_PATH=/home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/rsl_vx11 /home/robot/IsaacLab/.venv/bin/python export_onnx.py --ckpt /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_soup_50/model.pt --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_soup_50/export
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_soup50.py
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/vx11stack
HIM_RSL_PATH=/home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/rsl_vx11 /home/robot/IsaacLab/.venv/bin/python export_onnx.py --ckpt /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_soup_75/model.pt --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_soup_75/export
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_soup75.py
# W2-BC0 + flat6 soup negative
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_soup_bcflat6.py
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/vx11stack
HIM_RSL_PATH=/home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/rsl_vx11 /home/robot/IsaacLab/.venv/bin/python export_onnx.py --ckpt /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_soup_bcf6_50/model.pt --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_soup_bcf6_50/export
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_bcf6_50.py
# soup75 + BC0 0.2
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_soup_s75bc.py
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/vx11stack
HIM_RSL_PATH=/home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/rsl_vx11 /home/robot/IsaacLab/.venv/bin/python export_onnx.py --ckpt /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_soup_s75bc_20/model.pt --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_soup_s75bc_20/export
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_s75bc_20.py
# soup75 fine-tune (20 epochs lr 1e-4)
/home/robot/IsaacLab/.venv/bin/python tools/train_bc_w2.py --data data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc2_approachalt_s701.pkl data/w2_bc2_alt45_s701.pkl data/w2_dag2_climb_s701.pkl --data-weights 1 1 1 1 1 1 1 1 --epochs 20 --batch 8192 --lr 1e-4 --seed 2201 --threads 12 --init ckpt/w2_soup_75/model.pt --freeze-estimator --swing-weight 0.5 --flat-anchor-ckpt ckpt/w2_bc0_r01/model.pt --flat-anchor-weight 1.0 --flat-anchor-ep 3000 --out ckpt/w2_soup75_ft_r01
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/vx11stack
HIM_RSL_PATH=/home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/rsl_vx11 /home/robot/IsaacLab/.venv/bin/python export_onnx.py --ckpt /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_soup75_ft_r01/model.pt --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_soup75_ft_r01/export
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_soup75_ft.py
# flat5 + anchor 4.0
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/train_bc_w2.py --data data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc2_approachalt_s701.pkl data/w2_bc2_alt45_s701.pkl data/w2_dag2_climb_s701.pkl --data-weights 1 1 1 1 1 1 1 1 --epochs 100 --batch 8192 --lr 5e-4 --seed 2301 --threads 12 --init ckpt/w2_bc2_alt3_r01/model.pt --freeze-estimator --swing-weight 0.5 --flat-anchor-ckpt ckpt/w2_bc0_r01/model.pt --flat-anchor-weight 4.0 --flat-anchor-ep 3000 --out ckpt/w2_climb_flat5_anchor4_r01
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/vx11stack
HIM_RSL_PATH=/home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/rsl_vx11 /home/robot/IsaacLab/.venv/bin/python export_onnx.py --ckpt /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_climb_flat5_anchor4_r01/model.pt --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_climb_flat5_anchor4_r01/export
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_flat5_anchor4.py
# W2-DAG3 (soup75 rollouts)
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_soup75_ft.py
/home/robot/IsaacLab/.venv/bin/python tools/w2_collect_dagger.py --student-onnx checks/w2_soup_75/export/policy.onnx --episodes 300 --lanes lab,long --speeds 0.45,0.6,1.0,1.2 --label-mode k1012 --out-success data/w2_dag3_success_s701.pkl --out-fail data/w2_dag3_fail_s701.pkl
/home/robot/IsaacLab/.venv/bin/python tools/train_bc_w2.py --data data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc2_approachalt_s701.pkl data/w2_bc2_alt45_s701.pkl data/w2_dag2_climb_s701.pkl data/w2_dag3_success_s701.pkl --data-weights 1 1 1 1 1 1 1 1 1 --epochs 100 --batch 8192 --lr 5e-4 --seed 2401 --threads 12 --init ckpt/w2_soup_75/model.pt --freeze-estimator --swing-weight 0.5 --flat-anchor-ckpt ckpt/w2_bc0_r01/model.pt --flat-anchor-weight 1.0 --flat-anchor-ep 3000 --out ckpt/w2_dag3_r01
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/vx11stack
HIM_RSL_PATH=/home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/rsl_vx11 /home/robot/IsaacLab/.venv/bin/python export_onnx.py --ckpt /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_dag3_r01/model.pt --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_dag3_r01/export
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_dag3.py
# hard .5-command flat data + soup75 fine-tune
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_collect_flat.py --cmd-json configs/w2_flat_cmds_hard.json --episodes 300 --seed 801 --out data/w2_flat_hard_s701.pkl
/home/robot/IsaacLab/.venv/bin/python tools/train_bc_w2.py --data data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_flat_hard_s701.pkl data/w2_bc2_approachalt_s701.pkl data/w2_bc2_alt45_s701.pkl data/w2_dag2_climb_s701.pkl --data-weights 1 1 1 1 1 1 1 1 1 --epochs 30 --batch 8192 --lr 2e-4 --seed 2501 --threads 12 --init ckpt/w2_soup_75/model.pt --freeze-estimator --swing-weight 0.5 --flat-anchor-ckpt ckpt/w2_bc0_r01/model.pt --flat-anchor-weight 1.0 --flat-anchor-ep 3000 --out ckpt/w2_soup75_hard_r01
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/vx11stack
HIM_RSL_PATH=/home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/rsl_vx11 /home/robot/IsaacLab/.venv/bin/python export_onnx.py --ckpt /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_soup75_hard_r01/model.pt --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_soup75_hard_r01/export
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_soup75_hard.py
# flat5 + hard from start
/home/robot/IsaacLab/.venv/bin/python tools/train_bc_w2.py --data data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_flat_hard_s701.pkl data/w2_bc2_approachalt_s701.pkl data/w2_bc2_alt45_s701.pkl data/w2_dag2_climb_s701.pkl --data-weights 1 1 1 1 1 1 1 1 1 --epochs 100 --batch 8192 --lr 5e-4 --seed 2601 --threads 12 --init ckpt/w2_bc2_alt3_r01/model.pt --freeze-estimator --swing-weight 0.5 --flat-anchor-ckpt ckpt/w2_bc0_r01/model.pt --flat-anchor-weight 1.0 --flat-anchor-ep 3000 --out ckpt/w2_climb_flat5_hard_r01
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/vx11stack
HIM_RSL_PATH=/home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/rsl_vx11 /home/robot/IsaacLab/.venv/bin/python export_onnx.py --ckpt /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_climb_flat5_hard_r01/model.pt --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_climb_flat5_hard_r01/export
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_flat5_hard.py
# full transition / stand / stop
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_soup75_transition.py
# gait-targeted flat data
/home/robot/IsaacLab/.venv/bin/python tools/w2_build_flat_gait.py
/home/robot/IsaacLab/.venv/bin/python tools/train_bc_w2.py --data data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_flat_gait_s701.pkl data/w2_bc2_approachalt_s701.pkl data/w2_bc2_alt45_s701.pkl data/w2_dag2_climb_s701.pkl --data-weights 1 1 1 1 1 1 1 1 1 --epochs 100 --batch 8192 --lr 5e-4 --seed 2801 --threads 12 --init ckpt/w2_bc2_alt3_r01/model.pt --freeze-estimator --swing-weight 0.5 --flat-anchor-ckpt ckpt/w2_bc0_r01/model.pt --flat-anchor-weight 1.0 --flat-anchor-ep 3000 --out ckpt/w2_climb_flat5_gait_r01
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/vx11stack
HIM_RSL_PATH=/home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/rsl_vx11 /home/robot/IsaacLab/.venv/bin/python export_onnx.py --ckpt /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_climb_flat5_gait_r01/model.pt --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_climb_flat5_gait_r01/export
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_flat5_gait.py
# other terrains (wide/flightB/flightC/stones)
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_soup75_terrain.py
# K1012 teacher other terrains
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_k1012_terrain.py
# F160 frozen teacher other terrains
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_f160_terrain.py
# flightC data
/home/robot/IsaacLab/.venv/bin/python tools/w2_collect_dagger.py --student-onnx checks/k1012_m20/export/policy.onnx --episodes 120 --lanes flightC --speeds 0.3,0.45,0.6 --label-mode k1012 --out-success data/w2_fc_success_s701.pkl --out-fail data/w2_fc_fail_s701.pkl
/home/robot/IsaacLab/.venv/bin/python tools/train_bc_w2.py --data data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc2_approachalt_s701.pkl data/w2_bc2_alt45_s701.pkl data/w2_dag2_climb_s701.pkl data/w2_fc_success_s701.pkl data/w2_fc_fail_s701.pkl --data-weights 1 1 1 1 1 1 1 1 1 1 --epochs 100 --batch 8192 --lr 5e-4 --seed 3001 --threads 12 --init ckpt/w2_soup_75/model.pt --freeze-estimator --swing-weight 0.5 --flat-anchor-ckpt ckpt/w2_bc0_r01/model.pt --flat-anchor-weight 1.0 --flat-anchor-ep 3000 --out ckpt/w2_fc_r01
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/vx11stack
HIM_RSL_PATH=/home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/rsl_vx11 /home/robot/IsaacLab/.venv/bin/python export_onnx.py --ckpt /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_fc_r01/model.pt --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_fc_r01/export
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_fc_terrain.py
# stones y/z recheck
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_stones.py
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_stones_drive.py
# wide drive sweep
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_wide_drive.py
# flightC low-lr fine-tune
/home/robot/IsaacLab/.venv/bin/python tools/train_bc_w2.py --data data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc2_approachalt_s701.pkl data/w2_bc2_alt45_s701.pkl data/w2_dag2_climb_s701.pkl data/w2_fc_success_s701.pkl data/w2_fc_fail_s701.pkl --data-weights 1 1 1 1 1 1 1 1 1 1 --epochs 20 --batch 8192 --lr 5e-5 --seed 3101 --threads 12 --init ckpt/w2_soup_75/model.pt --freeze-estimator --swing-weight 0.5 --flat-anchor-ckpt ckpt/w2_bc0_r01/model.pt --flat-anchor-weight 1.0 --flat-anchor-ep 3000 --out ckpt/w2_fc_ft_r01
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/vx11stack
HIM_RSL_PATH=/home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/rsl_vx11 /home/robot/IsaacLab/.venv/bin/python export_onnx.py --ckpt /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_fc_ft_r01/model.pt --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_fc_ft_r01/export
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_fc_ft.py
# higher-alpha soups
/home/robot/IsaacLab/.venv/bin/python tools/w2_soup_hi.py
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/vx11stack
HIM_RSL_PATH=/home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/rsl_vx11 /home/robot/IsaacLab/.venv/bin/python export_onnx.py --ckpt /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_soup_90/model.pt --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_soup_90/export
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_soup90.py
# mis-lift/zero-creep stats
/home/robot/IsaacLab/.venv/bin/python tools/w2_flat_misraise_stats.py
# zero/stop data
/home/robot/IsaacLab/.venv/bin/python tools/w2_build_flat_zero.py
/home/robot/IsaacLab/.venv/bin/python tools/train_bc_w2.py --data data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_flat_zero_s701.pkl data/w2_bc2_approachalt_s701.pkl data/w2_bc2_alt45_s701.pkl data/w2_dag2_climb_s701.pkl --data-weights 1 1 1 1 1 1 1 1 1 --epochs 30 --batch 8192 --lr 1e-4 --seed 3201 --threads 12 --init ckpt/w2_soup_75/model.pt --freeze-estimator --swing-weight 0.5 --flat-anchor-ckpt ckpt/w2_bc0_r01/model.pt --flat-anchor-weight 1.0 --flat-anchor-ep 3000 --out ckpt/w2_zero_r01
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/vx11stack
HIM_RSL_PATH=/home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/rsl_vx11 /home/robot/IsaacLab/.venv/bin/python export_onnx.py --ckpt /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_zero_r01/model.pt --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_zero_r01/export
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_zero.py
# flat5 swing-weight 0
/home/robot/IsaacLab/.venv/bin/python tools/train_bc_w2.py --data data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc0_flat_s701.pkl data/w2_bc2_approachalt_s701.pkl data/w2_bc2_alt45_s701.pkl data/w2_dag2_climb_s701.pkl --data-weights 1 1 1 1 1 1 1 1 --epochs 100 --batch 8192 --lr 5e-4 --seed 3301 --threads 12 --init ckpt/w2_bc2_alt3_r01/model.pt --freeze-estimator --swing-weight 0.0 --flat-anchor-ckpt ckpt/w2_bc0_r01/model.pt --flat-anchor-weight 1.0 --flat-anchor-ep 3000 --out ckpt/w2_climb_flat5_sw0_r01
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/vx11stack
HIM_RSL_PATH=/home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01/src/rsl_vx11 /home/robot/IsaacLab/.venv/bin/python export_onnx.py --ckpt /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_climb_flat5_sw0_r01/model.pt --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/checks/w2_climb_flat5_sw0_r01/export
cd /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/w2_eval_flat5_sw0.py
# PPO/Critic feasibility (1 iter, W1 ppo_flat)
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/ppo_flat.py --ckpt /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_soup_75/model.pt --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_ppo_feas_r01 --iters 1 --envs 2 --steps 10
# PPO 60 iters
cd /home/robot/as2w-op-runs-20261217/him_flat_distill_fsall16_s601_r01
/home/robot/IsaacLab/.venv/bin/python tools/ppo_flat.py --ckpt /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_soup_75/model.pt --out /home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01/ckpt/w2_ppo60_r01 --iters 60 --envs 4 --steps 21
```

**本阶段结论：W2-DAG2 楼梯大幅改善（lab 全 6/6；long .45 4/6、.6+ 6/6），但原 W1 平地门 2/9、步态 6/15；flat 4x 后楼梯全 6/6（lab/long × .45/.6/1.0/1.2），但原地门仍 2/9、步态 7/15。W2.1 未完成；下一步需要 flat anchor/更强正则/回放，而非只加平地比例。**

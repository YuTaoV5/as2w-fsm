# 部署候选评估报告（2026-12-17 23:15；单 EMA 修正版）

> 任务：按用户 23:00 要求——**测评当前权重能力、按评估器找最强最鲁棒权重、给部署交付包**。
> 评估口径：**单次 EMA（训练=部署一致）**；ONNX 已烘腿 EMA(0.6)/轮 cap(0.50)/clip(±100)，评测/控制器不得重复做（旧"双 EMA"分数全部作废，见 `SINGLE_EMA_CORRECTION.md`）；遇立面口径 **(a)**（允许先触/受阻→立刻抬；不拖不滚；越沿 clear≥4–5cm；每腿各自抬；空抬/早抬≤10–15%；原"先抬后碰"仅参考）；全部 MuJoCo + 修正 harness；RL/训练不变。
> 数据来源：`validation/`（JSON）、`acceptance/*_GATE.md`、`SINGLE_EMA_CORRECTION.md`、`FINAL_TABLE.md`（旧双 EMA 仅历史）；C 的 `DEPLOY_EVAL_MATRIX.md` 为完整逐项表。

## 1. 候选总表（关键指标；★主推、†备选）
| 候选 | 随机 20 抽（摔） | 侧倾 均值/p95 | 横漂 p95 | 覆盖 60（n10 / 0.45 / 窄1.6） | S1 | canon / real / S12 / replay | 空抬/早抬 | clean | 左后/RR clear | full_clear | 折腿 / kneeLead / near | 结论 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| **U11a m40 ★** | **19/20（1）** | **13.6/21.8°** | 1.06m | 51/60（11/15、11/11、14/19） | 46/48 | 16/16、**12/16**、15/16、✓ | 43%/48% | 22% | 0.9/5.4cm | 49% | **168.9°** / **0%** / .633 | **主推：最平衡** |
| **U10a m120 †** | **19/20（1）** | 13.2/**17.2°** | 0.93m | **53/60（88%，最佳）**（12/15、11/11、15/19） | 46/48 | 15/16、7/16、11/16、nofall✓ | 41%/46% | 20% | 0.8/7.0cm | 46% | 待C表 / 0% / .583 | **备选：覆盖/侧倾最佳；real 弱** |
| U11a m60 | 18/20（1） | 15.9/48.3° | 1.09m | 41/60（7/15、6/11、12/19） | 46/48 | 16/16、16/16、14/16、✓ | 40%/44% | 25% | 0.7/5.0cm | 52% | 待C表 | 覆盖/侧倾差；canonical/real 强 |
| U10a m60 | **20/20（0）** | 11.7/23.3° | 0.79m | 52/60（11/15、11/11、15/19） | 43/48 | 7/16、16/16、13/16、✓ | 45%/49% | 22% | 1.1/7.0cm | 48% | **178.2°** / ~1% / .689 | **折腿 hack，不建议主部署** |
| U6a m60 | 19/20（1） | 13.4/27.4° | 0.66m | 51/60（10/15、9/11、13/19） | 46/48 | 16/16、16/16、10/16、✓ | 44%/47% | 21% | 1.1/6.4cm | 47% | 待C表 | 旧设计(342)；**S7 2/16**；无 proprio；备选参考 |
| U7d m60 | 17/20（3） | 18.5/53.7° | 1.26m | 52/60（9/15、9/11、14/19） | 待C表 | 待C表 | 42%/47% | **26%** | 0.6/5.6cm | **56%** | 待C表 | 遇立面 clean/full 最佳；随机/侧倾较差 |
| U11b m40 | 14/20（6） | 25.4/56.8° | 1.54m | 41/60（6/15、9/11、9/19） | **48/48** | **16/16、16/16**、9/16、✓ | 40%/46% | 20% | −1.5/4.0cm | 51% | 待C表 / **7.14%** / .581 | canonical 最强但随机不稳/kneeLead 差 |
| U8 m60 | 15/20（5） | 22.0/56.2° | 1.65m | 44/60（5/15、6/11、15/19） | **48/48** | 16/16、16/16、15/16、✓ | 44%/49% | 23% | 0.2/3.6cm | 54% | 待C表 | 旧 U8；随机不稳、RL clear 差 |
| A3c m75（旧主） | 12/20（8） | 27.0/55.8° | 1.33m | 31/60（6/15、8/11、8/19） | 47/48 | 16/16、15/16、11/16、— | 42%/44% | 8% | −4.9/−2.9cm | 48% | — | 修正后崩，不建议 |

（U11a/U10a 为 486 obs（+24 本体感觉）；U6a/U7d/U11b/A3c 为 342；U10a/U11a 训练用 post-cap wheel_req；C 最终表补充全部关节/多seed/30min。）

## 2. 评估器与评分（选型依据）
- **协议**：修正 harness（单 EMA；ONNX 烘 EMA/cap）；canonical `stair_legacy`（cmd 0.32–0.38、e_yaw、Option A、cap 0.50、486 obs）；MuJoCo 物理（μ=1.0，箱体台阶;随机/覆盖含 μ 0.5–1.1、jitter、平台、偏航/偏移）；每候选 random 20 + cover 60 + field 12 + rand2 20 + jitter 10 + encounter 20 + event + rear_lift + unified（S1/canon/real/S12/replay/joints）+ 下行（up 专家全 0；A2c 对照 13/20）。
- **硬门（不满足→不可作为完整放行）**：unified 无摔 & S1≥44 & canonical≥12/16 & real≥12/16 & replay；random≥18/20 & fall≤1；cover≥85%；roll p95≤30°；fold≤170°、kneeC≤1%、kneeLead≤2%、near≥0.6；遇立面（a）：empty/early≤15%、clean≥80%、RL clear≥4cm、full≥0.8、fp≤3、drag/rollup≈0。
- **加权**（0–100；当前值）：稳定性/防摔 25（random/cover/roll/fall）＋遇立面 25（empty/early/near/clean/RL clear/full/fp/drag/rollup）＋覆盖 15（cover/rand2/field/jitter/n10/0.45/窄）＋常规 15（S1/canon/real/S12/replay）＋安全/关节 10（fold/kC/kL/near/thigh/rear_lift）＋能力/可扩展 10（proprio/down 潜力/维护）。**当前无候选满足全部硬门**，故选"硬门失败最少 + 加权最高 + 风险可控"。
- **结果**：**U11a m40 = 主推**（random/roll 达标、canonical/real/replay 兼顾、fold/kL 达标、覆盖 85%）；**U10a m120 = 备选**（覆盖 88%/roll p95 17.2°/ydrift 0.93 最佳；但 real det 0/8、S12 11/16、near .583）；U10a m60 因后 fold 178–180° 折腿 hack 不作主；U11b m40 因随机 14/20、kneeLead 7.1% 不作主；U7d/U8/U9/A3c 因随机/覆盖/稳定性或 RL clear 落选。
- **鲁棒性加测**：replay 1-seed nofall：U11a m40 / U10a m120 / U11a m60 / U10a m60 / U6a m60 均 ✓（unified oneline）；**3-seed replay / canonical/real 多 seed / 30min 长程：进行中**（C 结果出来补入 `validation/`；旧双 EMA 30min 值作废）。

## 3. 主推 U11a m40 能力画像
**强项**：随机 20 抽 19/20（仅 1 摔）、侧倾均值 13.6°（p95 21.8°，top 候选最好之一）、横漂 1.06m；覆盖 51/60（85%）；常规 S1 46/48、canonical 16/16、real 12/16、S12 15/16、replay nofall；fold 168.9°、kneeLead 0%、kneeC 待 C 表；左后/RR clear 0.9/5.4cm；每级每腿都抬（all legs 1.0）；接触→抬中位 0.09s；空抬/早抬 43/48%（比 U7 的 41–44%? 同量级）、clean 22%（U7d 26% 最高）；无规则抬腿/无 FSM/无后处理改写（policy_autonomy）。
**弱项（必须如实）**：① 空抬/早抬 43/48%、near-face .633（目标 ≤15% / ≥0.8）——仍有 4 成抬腿发生在离沿口较远处；② clean 22%（目标 ≥80%）、左后 clear 0.9cm（<4）、full 49%（<0.8）、贴面≤3 帧 63%、drag 103/滚上 71 帧——"遇立面→快抬→越沿高→不拖不滚"尚未达标；③ 覆盖 85%（n10 11/15、窄 1.6 14/19；0.45 11/11）；④ S7 0/16、S8 0/12、S6 0/16；⑤ 下行 0、统一未成；⑥ 折腿 168.9° 略超 165 目标；前/后 thigh、kneeC 以 C 最终表为准；⑦ 未做 30min/多 seed（进行中）；⑧ 未上真机/ARM64 未构建；保护表为初值。
**为什么仍可作首轮候选**：在"单 EMA 真实控制器"下，它是唯一同时做到随机 19/20 + 侧倾 p95 21.8° + canonical 16/16 + real 12/16 + S12 15/16 + replay 无摔 + fold/kL 达标 + 覆盖 85% 的权重；其它候选至少一项明显更差（折腿 hack / 随机 14–17/20 / real 0/8 / 覆盖 68% / kneeLead 7%）。**定位：低速（0.30–0.32）短段（≤4 级→8–9 级）带保护首轮试验，不是全功能放行**。

## 4. 未达项与风险缓解
| 风险 | 影响 | 缓解 |
|---|---|---|
| 空抬/早抬 43/48%、near .633 | 在长踏面上仍可能"提前抬/前轮悬空"，观感/效率差 | U12 已按"去 prelift/edge 奖励、只奖受阻→快抬→clear、empty 1000–1200"训练；首轮低速短段，操作员 L1 |
| clean 22%、RL clear 0.9、full 49%、drag/滚上 71 | 后轮（尤其左后）仍可能贴面推/滚上，非 (a) 满标 | U12 RL×8/RL clear 800/unload、longface 600/rollup 700/drag 600；真机盯左后轮/贴面帧 log |
| fold 168.9°（>165）、thigh/kneeC 待 C | 关节接近限位；折腿风险 | 训练 fold 60–80/后 fold≤165；真机保护表 + 首轮短段；C 最终关节表确认 |
| S7/S8/S6 0、下行 0 | 不能直行/停启/转向/下楼 | 首轮只做直线到顶；U12/D12 继续；统一/下行另行验收 |
| 覆盖 85%、n10 11/15 | 长梯/窄边失败概率高 | 首轮现场 8–9 级（≈n8–9）先试；n10/窄边不进首轮 |
| 保护表初值（腿速 HARD 18） | 可能误停或漏停 | 用固件楼梯表 + 1217 low_capture 回放标定；首轮 WARN 只记录、HARD 停；操作员 L1 |
| 未构建/未真机 | 无实机证据 | 交付包=候选+补丁+测试卡+回滚；先台架/回放/低速短段；异常即回滚 v449 |
| 30min/多 seed 未完成 | 长时稳定性未知 | C 正在补；未出前不宣称长期稳定；首轮每次 ≤1–2 分钟 |

## 5. 下一步（不停止训练）
1) **U12/U12b**（B 已起）：去 prelift/edge → 只奖励"受阻→1–3 帧内抬→越沿 clear≥4–5→full→RL 各自抬"；empty/early 1000–1200；fold/kneeLead；canonical 35%；RL 单独课程；目标把 clean→≥80%、empty/early→≤15%、RL clear→≥4、full→≥0.8、cover→≥90%、S1/canon/real/replay 稳。
2) **D12 下行**（A2c m15 warm；全随机下行 + n10/平台/ydrift/roll；目标 cover_down≥18/20、n10≥3/4、ydrift p95≤0.5m）→ 再统一/蒸馏。
3) **U11a/U10a 继续 m100–m180 滚动**（U11a m100 16/20 已回落 → m40 目前最佳；U10a m120 备选）。
4) **多 seed/30min**（C）；**C++ 补丁/ARM64 构建/台架/真机**（需部署机/构建树）；**保护表固件标定**。
5) 新版权重复评后按同一矩阵替换本包 primary/fallback（版本号更新、SHA 更新、保留本版作回滚）。

---

## 6. 评估器最终评分（C，`docs/DEPLOY_EVAL_MATRIX.md`）与最终选型
| 排名 | 候选 | 硬门 | 加权总分 | 选型 | 关键说明 |
|---|---|---|---|---|---|
| 1 | U10a m60 | 3/8 | 55.5 | 不作主推 | random 20/20 fall0、roll 11.7/23.3、cover 52/60；**后 fold 178.2° 折腿 hack、S1 43/48、canon 0|7、kL 0.8%/kneeC 1.3%** |
| 2 | **U11a m40** | **6/8** | **53.5** | **PRIMARY** | 仅失 G7(enc)/G8(down/unified)；random 19/20 fall1、roll p95 23.4、cover 51/60、S1 46/48、canon 8|8、real 8|4、S12 15/16、replay 3/3 gate no-fall、fold 168.9/167.9、kL 0、near .633 |
| 3 | **U6a m60** | 5/8 | 51.0 | **ALTERNATE**（342 obs） | S1 46、canon 8|8、real 8|8、replay nofall、random 19/20、cover 51/60；S7 2/16、near .559、kL 1.38%、fold 165.7/158.7 |
| 4 | **U10a m120** | 4/8 | 46.3 | **FALLBACK (cover/roll)** | cover 53/60=88%、roll p95 19.2°、random 19/20；real 0|7、replay fail、near .583 |
| 5 | U11a m60 | 3/8 | 45.3 | 备选趋势 | 空抬 40/early 44/clean 25 最佳趋势；cover 41/60、roll 48.8°、kL 4.4% |
| 6–15 | U10a m100/m80、U8 m60、U11a m80、A3c、U9b m40、U11b m40、U7d m60、U8 m100、U11a m100 | — | 6.6–40.4 | 落选 | 见 C 矩阵；A3c 修正后崩（12/20、cover 31/60）；U11a m100 16/20（回落） |

**最终结论**：**主推 U11a m40；回滚/备选 = U6a m60（canonical/real/replay/简单）或 U10a m120（覆盖/滚转最佳）**；U10a m60 虽加权最高，但折腿 hack/S1/canon 不允许作主推。**交付定位：当前最强最鲁棒候选 + 明确未达项 + 真机低速短段试验 + 回滚**。
**主推 U11a m40 多 seed/回放实测（C）**：replay 3 seeds mixed-gate 3/3 no-fall（s0 hard-tape 摔、s1 stair-tape 摔 → 单 tape 2/3）；`ff_det` 32/32 成功 0 摔；`ff_jit` 24/32（7 摔）；**30min 长程待补**；U11a m40 的 rand2/jitter/field 数据 C 未全跑（标待补）。
**U12/U12b/D12 进行中**：目标空抬/早抬≤15%、clean≥80%、RL clear≥4、full≥0.8、near≥0.8、fold≤165、cover≥90%、S1/canon/real/replay 稳；D12 下行（A2c warm）cover_down≥18/20、n10≥3/4、ydrift≤0.5m；出来后再按同一矩阵替换 primary/fallback（版本/SHA 更新）。

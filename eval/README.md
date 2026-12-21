# eval/ — 评估与对照数据

- `y23/`：Y23 系列（v441/v446/v447/v448/v449）
  - `v441/`：v441 包内网格复现脚本（`grid441.py`、`pair441.py`、`score442.py`、`verify_package.py`、`conf_route.py`、`mj/` 等）与 `all441.csv`/`grid441.csv`；运行：`cd eval/y23/v441 && python grid441.py v449`（输出写 `grid441/`）
  - `entry_v446_v447_v448/`：v446/v447/v448/v449 入口条件日志（`entry447/448/449.log`、`flip_*.log`）与本机 grid CSV（`p3_grid_*`）
  - 根目录：`all441.csv`、`grid441.csv`、`grid441.py`、`pair441.py` 与 v398 同期文件
- `y22/`：Y22 旧评估（`mj_strict.py`、`lateral.py`、`slope.py` 等）
- `official/`：官方对照脚本（`flat_sim.py`、`run_flat.py`、`as2w_fsm_test.py`、`hs_lib.py`、`s2s_common.py`）
- `anymotion/`：AnyMotion 官方 as2w 104 技能复现证据（2026-12-16）：`official_skills.csv`、官方评估 JSON、`xml_scene_rerun.csv`（本仓库 runner 复跑，104/104）与 `repro-20261216-README.md`；详见 `eval/anymotion/README.md`
- `real_course/`：实验室真实楼梯场景 `as2w_real_course.xml`（与 `flat/as2w_scene.xml` 内嵌的 lab_stairs 对应）
- `migration_20261216/`：全局统一官方 mjlab 配置的迁移验证证据（统一模型/Sim/AnyMotion/翻旋转重调；AnyMotion 104 独立+in-world；**v449 楼梯/入口/石阶与部分 STUNT 未过门**；诊断脚本；归档分支 `unify-official-mjlab`）；结论见 `docs/global-unify-migrate-status-20261216.md`
- `fsm_anymotion_split_20261216/`：**最终方案**（FSM 回原本体配置 + 官方 AnyMotion 独立长程脚本）验证日志：`verify_v441`、`test_flip_chain`、`test_stair_assist`（53 OK/0 FAIL）、`test_anymotion_long`（104/104 strict + 位置承接）、窗口 smoke；详见 `eval/fsm_anymotion_split_20261216/README.md`
- `world_wide_long_stairs_20261218/`：2026-12-18 新场景（宽踏面楼梯 y=-10.2 + 长楼梯 y=-5.2）验证：精确 AABB/探针（P3 专家独立，未接入）、`test_flip_chain`（17 OK+1 故意 PASSIVE）、`test_stair_assist`（53 OK/0 FAIL）、`verify_v441`（与基线一致）、P3 新场景 GUI 日志
- `p3_stair_20261217/`：P3 楼梯专家交付包（U11a m40/U10a m120）存档说明（未接入 FSM，用户 2026-12-18"先不替换"）；权重在 `policies/p3_stair_*`，文档在 `docs/p3-stair-handoff-20261217/`
- `f160_stair_20261221/`：2026-12-21 v453 F160 上楼策略在 FSM MuJoCo 的测试与接入证据：golden 120 帧误差 0；`test_f160_stair` 22 OK/0 FAIL（lab/wide/long 自动→停顶 FS、flightB/flightC/stones/flat legacy、manual、latch）；`test_stair_assist` F160 53 OK/0 FAIL / legacy 53 OK/0 FAIL；`verify_v441`（lab 停顶 FS x=2.29）；flip 链 17 OK+1；probe 直驱（lab/wide/long 到顶，flightB yaw±10 0/2，flightC 0/2）；P3 GUI 日志
- `unified_models_20261221/`：2026-12-21 晚 — **删除全部场景/几何自动逻辑**（无 approach 对正/居中、自动识别/接管/停顶）+ F160 作为第二个「合一模型」按键切换（`2`=v449、`v`=F160）证据：`test_unified_models` 21 OK/0 FAIL（含静态审计）、F160 手动平/梯/切换探针、v449 原始楼梯、flightC 起点敏感诊断、verify_v441_raw/y22/v398、flip 链、P3 GUI 日志
- `f160_stair_20261221/`：**历史/已被取代** — 当日早先的 F160 approach 自动接管实验（代码/测试已删除）；保留作历史，现行见 `unified_models_20261221/`

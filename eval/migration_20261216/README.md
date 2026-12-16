# eval/migration_20261216/ — 全局统一官方 mjlab 配置：迁移验证证据

状态：**迁移进行中**（分支 `unify-official-mjlab`）；`main`/P3 仍为双合同基线 `f38ea78`（tag `baseline-dual-contract`）。
总结：`docs/global-unify-migrate-status-20261216.md`。

| 文件 | 内容 |
|---|---|
| `uni_flip_chain_20261216.log` | 统一模型 `test_flip_chain.py`：**17 OK + 1 故意 PASSIVE**（18 项） |
| `uni_flip_chain_pass2_20261216.log` | 调参中间轮（REF_SCALE=1.2 / 侧空翻全 tape / FLIP_REST_UP 前）——保留用于说明调参过程 |
| `uni_stair_assist_20261216.log` | 统一模型 `test_stair_assist.py`：**7 OK / 46 FAIL**（lab/石阶/慢速/flightB 多数失败；平地/走廊/障碍带 OK）——**已知阻塞** |
| `uni_verify_v441_20261216.log` | 统一模型 `verify_v441.py`：平地 12 项 + 停 3 s OK；lab 楼梯 4/4 失败、lab yaw 8/8 失败；flightB 部分 OK；碎石/圆锥 OK；旧石阶失败——**已知阻塞** |
| `uni_entry_v449_20261216.log` | 统一模型 `test_entry_v449.py`：**11 项 FALL**（lab 全部 + flightB yaw−10/−15）——**已知阻塞** |
| `uni_inworld_all_104_20261216.log` | 统一模型 in-world **单会话 104 clip**：`runs=104 strict=104 full=104`，结束 FS、z=0.4525、up=1.0，51 s，无 Traceback/abort |
| `uni_diag_sideflip_backflip.out` | 侧空翻(全 tape) 后排队后空翻失败的诊断（残余 roll/yaw；`FLIP_REST_UP=0.995` 修正） |
| `tune_flips.py` / `tune2.py` | 翻/旋转调参探针（REF_SCALE、HOLD_FRAME、H_START_FRAME、FLIP_REST、Spin SUBSTEP 等） |
| `probe_unified_skills.py` | 统一模型下 FS/后空翻/侧空翻/SPIN/TRICKS/STUNT/GETUP/平走的初始探测 |
| `diag_flip.py` | 旧基线 vs 统一模型 空翻/侧空翻逐帧对照（pitch/z/up） |
| `diag_seq.py` | 侧空翻→排队后空翻 时序/姿态诊断 |
| `diag_stairs_unified.py` | **楼梯根因诊断**：旧增益/轮 kd/无自碰撞/无 armature/solref 0.007/无 PMSM/无辅助/变速 全部失败 → 指向机器人碰撞几何 + v449 训练合同失配（需重训） |
| `test_unified_misc.py` | AnyMotion 姿态恢复、STUNT 1..11、TRICKS sit/shake/twist/jump |

复现：见 `docs/global-unify-migrate-status-20261216.md` §5。所有结果均为 MuJoCo 仿真（P3，`venv mujoco`：mujoco 3.2.3 / onnxruntime 1.23.2）。

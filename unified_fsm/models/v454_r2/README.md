# v454 r2 | SIM_ONLY
单文件 v454r2.onnx。源仓库 03-仿真sim2sim/回放与验收脚本/as2w_fsm/unified_fsm/models 下 v449/v449.onnx 与 f160_v453/policy.onnx，SHA 见 manifest.json。交付目录运行 python -B build.py 然后 python -B smoke.py，依赖同仓库 FSM 与 MuJoCo 4.0.1。
上楼分支直接使用 F160，取消旧 vx 0.48 裁剪、镜像、转向注入与动作差动，保留上次动作和输出的单位转换。外层自动路由、停车、切换保护及其他基座不变。接口见 actual_runtime_flags.json。图内仍有 F160 原生轮限。ORT 提示删除未使用镜像常量属预期。
256 组持续上楼对拍，含训练范围外输入。闭环固定直行，平地 3 秒，flightB/C 各 12 秒，指令 0.30–0.80 步长 .10，每格单次。重力 z > -0.5 停止。r2 的 C 0.60/0.80 超限，r1 的 B 0.50、C 0.80 超限。未统计登顶率。无额外场景规则。停车和恢复未验收。
沿用原 FSM kd1 仅作同条件诊断，F160 训练 kd2、接触限位和 jam_brake 未对齐。禁止实机替换。引用官方基准：root 约 0.39 m、pitch 约 ±32°、单轮抬升 4–7 cm、周期 0.43–0.57 s、轮持续滚动来自 官方楼梯步态基准 §2–§4。本轮未验收姿态。

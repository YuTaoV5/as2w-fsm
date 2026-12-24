# F160 S8 适配候选 · SIM_ONLY

P3 运行目录 /home/robot/f160_s8_adapt。以交接的 unified_fsm 为基线，在副本上验证，未修改原目录。包为增量源码和证据，依赖原项目的 env、models、tests、eval 及仿真环境。请在独立副本中使用，先核对 BASE.sha256。只做仿真，不含真机入口。

## 复跑

```bash
cd /home/robot/f160_s8_adapt
source ~/venvs/mujoco/bin/activate
export OPENBLAS_NUM_THREADS=1
bash build_s8.sh
python probe_s8_falls.py
python probe_fall_recovery.py
python probe_auto.py
python verify_adapt.py
python probe_new_s8.py
python tests/test_unified_fsm.py
```

## 实现

- f160_roll.py 在进入核心前用 IMU 和编码器判断是否先阻尼、收拢、三段侧撑、回收。先按固定方向，必要时镜像重试一次。背面不会直接进入 S8。预处理最多 22.4 秒，之后核心有独立超时。预处理复用 Output::torque 的保护。仅 GETUP 用 800 Hz qfrc，退出恢复原 plant。
- 起身阶段通过已有构造参数选髋 ±0.10，解决 F160 已站直但 ±0.15 的误差超过 0.14 而反复确认的问题。未放宽确认门限。HOLD 降到 50/2 并保持 2 秒后交回原 FACTORY_STAND，工厂站姿按原 FSM 200/4 和原目标执行。不是持续 50/2 保持版本。
- 仅倾倒 guard 进入 PASSIVE 后等待至少 60 帧，在 4 秒内检测到腿速 <1.7、轮速 <4、机身角速率 <1 时触发。每次 reset 至多一次自动尝试。等待期间 u 或 8 不绕过等待，0 取消；停止后可手动重试。自动背面恢复走外部预处理，不跳过 S8 入口限制。
- 后大腿下限对齐模型 −1.30 rad。沿用原封装向控制器输入裁剪值，同时记录原始角度超限。F160_METRICS 中 peak 为最大实际指令力矩占额定比例，speed 为腿速峰值，over 为最大原始角度越界 rad，clip 为原始 PD 超过 58% 的子步数。仅统计 GETUP，不覆盖 PASSIVE 和工厂站姿。未实现原始角度越界锁存，不能作为真机放行依据。

## 验证

results/base_roll、base_walk 为原始失败复现。ds8_falls.log 的 5 例手动通过，dfall_recovery.log 与 dauto.log 各有平地急转及楼梯冲撞 2 例恢复。dnew_s8.log 保留 READY 和腹趴对照。test2.log 为原套件 82 OK。extra2.log 的 27 个正负滚转和俯仰组合均自动进入工厂站姿并再保持 1 秒，0 取消通过。27 例峰值力矩比例 57.17%，最大腿速 3.73 rad/s，15 例存在角度越界，最大 0.00210 rad。自动楼梯例越界 0.00464 rad，腹趴对照约 0.00814 rad。部分轨迹会先滚到背面。未重测旧 S8 全量随机关节和强推库。下一步核查被动落地时的原始关节越界与进入时机。

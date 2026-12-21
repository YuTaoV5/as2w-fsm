# eval/ — 新独立 FSM（F160 原生环境）证据

对应实现：`../unified_fsm.py`；说明：`../README.md`；设计/诊断背景：`../../docs/f160-fsm-gap-analysis-20261221.md`。
**SIM_ONLY**；无场景自动逻辑；F160 交付环境资产原样。

| 文件 | 内容 |
|---|---|
| `test_unified_fsm.log` | P3 运行 `python tests/test_unified_fsm.py`：**36 OK / 0 FAIL**（env/合同审计、F160 contract parity 0 差、READY 冻结、STAND 动态保持、7 条 lane + lab ±10 / wide +10 的 v+W→8、flat 前向/零杆/反向/转向/横移/space、键/lane 重置、tilt guard、静态审计、CLI smoke） |
| `p3_cli_smoke.log` | P3 headless CLI：native4 / lab / lab yaw+10 三段 `F160WALK→FACTORY_STAND`（含 `[smoke]` JSON） |
| `p3_gui_unified.log` | P3 新 FSM GUI 启动日志（`[unified]`、`[plant]`、`[model]`、`[f160]`、`[keys]`、`[lane]`、0 error） |
| `proto_*.log`（若在） | 原型阶段 F160-native 世界/timing 扫时（`probe_*` 日志在工作区 `_workbench-temp/`；最终数值以 `test_unified_fsm.log` 为准） |

复跑：
```bash
cd /home/robot/unified_fsm && export PATH=/home/robot/venvs/mujoco/bin:$PATH
python tests/test_unified_fsm.py
./run.sh --headless --lane native4 --script "F160WALK:4.4,FACTORY_STAND:2.6" --cmd 1.2,0,0
```

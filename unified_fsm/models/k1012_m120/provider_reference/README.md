# AS2-W · K1012 m120 合一模型 · SIM_ONLY r1

部署 Agent 从根目录 v454r2.onnx 开始。以 manifest.json SHA256 识别版本，旧版也使用此文件名。reference 下两个模型仅供离线对拍。保留 v449 平地、下楼和路由，上楼替换为 K1012 m120。未加入自动减速或提前感知。

## 离线核验
安装 numpy、onnx、onnxruntime 后运行 python verify.py。脚本在临时目录重建图并与交付图比较，对三分支各测256组。evidence/parity.txt 记录本机结果。平地、下楼与 v449 对拍，上楼与原生模型做单位转换后对拍。SHA256SUMS 用于核对全部文件。evidence/audit_full_m120.py 是 P3 专用仿真复测脚本，依赖 ~/unified_fsm。

## 包装接口
50 Hz，float32。obs[1,342] 为六帧，最新在前。起始重复首帧六次，memory[1,4]、last_raw、整形指令初始为零。每拍回填 next_memory[1,4] 和未缩放 action[1,16]，分支切换保持历史，不周期重采指令。
每帧57维依次为机身角速度×0.25、机身系投影重力、整形后 vx/vy/wz、16维相对关节位置（轮位置清零）、16维实测有符号速度×0.05、16维上一拍原始输出。腿序 FL FR RL RR，每腿 hip thigh calf，最后四轮同序。参考站姿左髋 −0.15、右髋 +0.15、thigh 0.60、calf −1.20 rad。指令范围 [−0.8,1.2]、±0.4、±0.8，仿真每秒加速限幅 4/3/6，减速 5/3/6。
包装仿真将 action 的髋和轮乘0.5，其余乘1，再裁至±100。腿按参考站姿加0.25倍，轮乘10。不可再套原生模型缩放。reference/export.json 与 contract.py 仅描述原生上楼训练侧。

## 放行状态
motion_gate CLOSED，hardware_enabled false。包装诊断轮 KD1，上楼训练轮 KD2。未提供经认证的合一硬件 actual_runtime_flags，不得复用旧包开关。未覆盖现役模型。需先逐项解决增益、接触限位、历史与动作包装差异，变更需新 policy_id、重新回放、双引擎验收和编译。按项目 AGENTS.md 核对读写髋符号全+1、映射指纹、DDS raw 和离线审计。未完成真机放行，任何动作需现场当次明确许可。
满杆1.2持续指令完整FSM仿真9/18登顶，long 0/6。外部降至0.32的16/18不得作为默认能力。未验收高速上楼、左右对称及停车恢复。

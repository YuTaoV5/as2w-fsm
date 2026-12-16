# AS2W Y23 v441-sim-r1 集成交付

仅限离线接入和 MuJoCo 仿真，motion_gate=CLOSED。未授权硬件启动。主图 v441.onnx，对照 v439.onnx。443/444 对齐实验未入选。版本由 MANIFEST.json 与实际模型 SHA256 绑定，图内没有版本元数据。SHA256SUMS 仅校验完整性，没有数字签名。deploy.yaml 使用 JSON 兼容 YAML，硬件包线与超时未定。没有 C++ 控制器、发布器、整图 Torch 对拍、完整训练链或真机验收。

## 验证

解压后在本目录依次执行

    python -m pip install -r requirements.txt
    python verify_package.py
    python pair441.py
    python replay.py

replay.py 在临时目录复跑 14 cm × 8、+15°、0.85 m/s、碎障入口，核对 530 帧。环境差异会影响接触轨迹。ort_smoke.npy 每行 float32 为 obs[342]、memory[4]、action[16]、next_memory[4]，仅用于 Python ONNX Runtime 回归和后续跨语言对拍。关节顺序、增益、等效动作比例见 deploy.yaml。禁止将等效比例与仿真分步比例重复相乘。使用 actual_runtime_flags.json 的新帧优先顺序，每个场景从零记忆开始并回传，上一帧动作用原始输出。四维记忆视作整体，勿自行覆写或手选模式。控制 50 Hz，仿真 200 Hz。停止仿真才丢弃记忆，清零记忆不能替代停车。

## 验收范围

主图直接使用运动命令与本体观测。all441.csv 为主图 120 例，grid441.csv 为对照，切换窗口在 grid441 目录。review444.md 详述四级 52/60、八级 44/60，分别跌倒 6、8 次。路线通过不代表速度达标。初始方向正负不对称，楼梯中途停车、斜坡故障、高速下楼、真实时延均未在本版放行。review431.md 与 review440.md 为历史说明，历史试验全量数据不在本包。y23_export_d60/export.json 仅是子图资料。可选 shared397.py 和 novel398.py 依赖已知初始航向和静止校准，未参与本次 120 例，不代表 v441 已通过长程验收。原 v398 的结果不能继承。

需要复跑全部工况时请先复制一份目录，在副本运行 python grid441.py v441，避免覆盖原切换轨迹。

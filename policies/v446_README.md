# AS2W v446-l28-d6-r1

主图 v446.onnx。以交付版 v441 为底图，仅装入 P3 指定权重的 estimator.encoder 与 actor。上行 LEGMODE28 替换 14 个张量，下行 DOWN6 的 14 个张量已逐一重写，与底图数值一致。DOWN_DOWN6_m100.pt 文件内 iter 字段为 0，以指定完整 SHA256 标识来源，未将文件名中的 100 写成实际迭代元数据。详见 MANIFEST.json。

保留 v441 的平地和坡道分支、自动切换、镜像、历史、制动、动作处理和高速爬楼子图 vx 输入上限 0.48。未移植 P3 训练栈或另调参数。主图为 342+4 → 16+4，50 Hz，记忆初始清零，之后回传 next_memory。见 deploy.yaml 与 actual_runtime_flags.json。deploy.yaml 为 JSON 兼容 YAML。版本由清单与图哈希绑定。上层航向辅助仍为可选图外代码。

按要求没有推理、仿真、性能测评、跨语言对拍或硬件验收。旧结果不继承。未提供 C++ 部署树。motion_gate 关闭。包内两个 pt 供追溯，运行整图无需加载 pt。

python verify_package.py 仅核对文件和模型结构。若自行复验，可在包根目录运行 python grid441.py v446，脚本名沿用底包，模型由参数指定。轨迹写入 grid441 目录。依赖见 requirements.txt。

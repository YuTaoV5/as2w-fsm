# AS2W Y23 · v398 仿真交付
最新统一策略用 v398.onnx，v346.onnx 是回归对照。无需拼接或平均权重。禁止真机接管。版本号仅标记本次仿真包，原图未改写。完整能力指现有功能与证据一并交付，8 项正式验收仍为 0 项关闭。

在解压目录运行 python -m pip install -r requirements.txt 和 python verify_package.py。先在压缩包外核对整个 ZIP 的 SHA256。包内校验为完整性检查，无数字签名。ort_smoke.npy 每行依次为 obs、memory、action、next_memory，是合成输入的 Python ORT 回归样本。没有整图 Torch 或 C++ 对拍、现场命令包线、硬件保护或启动授权。deploy.yaml 是 JSON 兼容 YAML，仅描述仿真。

查看 shared398.md、Y23-progress.md 和 actual_runtime_flags.json。旧报告提及的探索版本、训练工程及原始 checkpoint 未收录。v346 的专项成绩不能归给 v398。后轮受阻修正仅改善一个配对工况。v398 长程 26/32，斜入带转向跌倒 12/96。楼梯中途停车风险未解除。长程有图外航向模块，初始航向已知。

复核已存轨迹用 python compare398.py。需要重算时先复制解压目录，在副本依次运行 python audit398.py 和 python novel_audit.py。重新仿真用 python novel398.py v398 或 python shared397.py v398，会覆盖副本中的同名轨迹。只运行单条可用下列命令，运行目录为副本根目录。

    python -c "import novel398 as n; print(n.trial('v398',917,3))"

以 novel398.py 调用链为准，mj_strict.py 顶部描述旧默认值。控制 50 Hz、物理 200 Hz，轮速度反馈开启，轮 kv=1，动作比例仅应用一次。入口清零记忆，持续回传，退出仿真后丢弃。禁止用清空记忆替代停车。

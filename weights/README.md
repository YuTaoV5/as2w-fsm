# 权重位置

每个 ONNX 都是 Git 实体文件。表中张量按单个机器人运行时的 batch=1 表示，DR199、滑行与回落导出使用动态 batch。

| 任务 | 仓库内路径，相对 weights/ | 输入 → 运行时取用的输出 |
|---|---|---|
| model_2250 | [flat/exported/policy.onnx](flat/exported/policy.onnx) | obs 560 → actions 16 |
| rise_v64 | [risev64m23000/policy.onnx](risev64m23000/policy.onnx) | observation 53 → action 16 |
| glide_d | [glide_d.onnx](glide_d.onnx) | observation 50 + history 10×50 + command 3 → issued 16 |
| land_mode2 | [landmode2/policy.onnx](landmode2/policy.onnx) | observation 53 → raw_action 16 |
| dr199 | [dr199/policy.onnx](dr199/policy.onnx) | obs 57 → action 16 |
| AM7 | [anymotion10/models/](anymotion10/models/) 下的三位编号目录 | obs_hist 10×60 + goal 470 → action 16 |

- [net.py](../src/runtime/net.py) 的 `MODEL['glide']` 指向原始 [mode2_v1_5000.onnx](mode2glide5000/mode2_v1_5000.onnx)。默认 `Net` 加载的是 `glide_d.onnx`，额外输出 raw 和 cenet 没有直接作为关节命令。
- [support/](support/) 保存查表轨迹、固定回放帧、原始模型配套资料和对拍输入。它们和策略版本绑定。
- [anymotion10/](anymotion10/) 原样保留十个模型以及全部 71 项校验文件。只有 094、096、097、100、101、103、104 绑定到菜单。095、098、102 为原包其他动作。该库与新 landing 十动作不同。
- 新平地候选放 `weights/custom/<id>/`，按 [注册教程](../docs/TASKS.md) 准备。默认忽略自定义目录，避免误提交实验权重。
- [config/layout.lock.json](../config/layout.lock.json) 的 `profiles.<版本>.files` 是从机载相对路径到本仓库源文件的映射。上传前校验装配结果，不在生成物里改参数。

# AS2-W · MuJoCo 单窗口仿真

**主交付为 H3D 2250。** 在仓库根目录运行 `./run.sh`，平地行走和上下楼梯使用同一份权重。AnyMotion 在当前机器人上播放，检查通过后自动收起菜单、恢复行走策略。窗口、相机、位置和朝向连续保留。

[快速启动](#快速启动) · [手柄操作](#手柄操作) · [复测与限制](#复测与限制) · [权重和训练合同](unified_fsm/eval/h3d_2250_20261229/README.md)

![H3D 2250 在统一 MuJoCo 场景中攀登 lab 楼梯](docs/h3d-2250-lab.jpg)

*P3 仿真回放，lab 楼梯，前进指令 0.48 m/s。仅用于仿真，未做真机验收。*

## 快速启动

以下命令从仓库根目录运行。P3 验证环境为 Linux x86-64、Python 3.12、MuJoCo 3.12.0。图形界面需要可用的桌面显示和 OpenGL。首次使用 V12 起身时会用 g++ 编译本地控制库，需要 C++17 支持。

```bash
git clone https://github.com/YuTaoV5/as2w-fsm.git
cd as2w-fsm
python3.12 -m venv .venv
.venv/bin/python -m pip install -r unified_fsm/requirements.txt
./run.sh
```

仓库已包含 [ONNX 权重](unified_fsm/models/h3d_2250/exported/policy.onnx)、[deploy.yaml](unified_fsm/models/h3d_2250/params/deploy.yaml)、[合同](unified_fsm/models/h3d_2250/contract.json) 和动作资源。无需训练目录或 Isaac Lab。已有环境可以用 `AS2W_PYTHON=/path/to/python ./run.sh` 指定解释器。

启动时左上角显示 **H3D 2250**，右上角显示 **READY**。先让摇杆回中，再向前推左杆或按 W 起步。

```bash
./run.sh --lane flat               # 平地动作区
./run.sh --lane lab --view chase   # 楼梯起点，追尾视角
./run.sh --model him_p9500_d05     # 切换到 D05
```

## 手柄操作

使用 Linux evdev 读取 DualSense。手柄支持热插拔，当前用户需要对应输入设备的读取权限。

| 操作 | 手柄 | 键盘 |
|---|---|---|
| 前后、侧移、转向 | 左杆移动，右杆转向 | W / S、A / D、Q / E |
| 精细速度 | 按住 L2，左杆前推到底为 0.48 m/s | Z 切换半速 |
| 上一个 / 下一个场景 | L1 / R1 | 1 回出生点，3 平地，4 楼梯 |
| 下一档 / 上一档权重 | ↑ / L2 + ↑ | `]` 直达 H3D，X 选 D05 |
| 追尾、自由环绕、固定方位跟随 | L3 循环 | C |
| 选动作并播放 | 按住 R2，← / → 选动作，↑ / ↓ 换类别，再扣 L2 | F 打开菜单，Y 输入编号，回车 |
| 重播上次选择 | 按住 R2 再扣 L2，首次默认 100 号跳跃 | F 打开菜单后按编号选择 |
| 重置当前场景 / 收起菜单 | 主界面按 Start / 菜单中按 Start | R / F |
| 进入被动状态 | Select | 0 |

**动作结束后**，看到 HOLD 时松开扳机并让摇杆回中，再推任意方向就能走，无需按 Start。检查失败时不会自动行走。切位置、权重或相机前请先松开 R2。L1 / R1 会把机器人放到目标场景起点，并保留当前权重。

[完整按键与十档权重](unified_fsm/README.md) · [同一场景中的动作和起身](unified_fsm/eval/shared_world_20261229/README.md)

## 复测与限制

无显示器时可直接验证平地行走和动作回切。以下命令不读取现场手柄。

```bash
sha256sum -c SHA256SUMS
./run.sh --headless --lane flat --cmd 0.48,0,0 --script FLATWALK:2
./run.sh --lane flat --anymotion 100
./run.sh --list-anymotion
.venv/bin/python unified_fsm/tests/test_h3d.py
```

| 检查 | 结果与范围 |
|---|---|
| [PT 与 ONNX 对拍](unified_fsm/models/h3d_2250/parity.json) | `model_2250.pt` 对应 `eval_02251`。平地、上楼、下楼各 480 帧，最大绝对差 2.87 × 10⁻⁶ 以内 |
| [统一场景路线](unified_fsm/eval/h3d_2250_20261229/routes.json) | flat、lab、wide、long、flightB、flightC 各 7 次，42/42 到达目标区。只检查到达，未测停顶和长程 |
| [单窗口交互](unified_fsm/tests/test_pad_viewer.py) | Xvfb 和模拟 DualSense 验证切权重、视角、位置、100 号跳跃及推杆继续走 |
| [动作目录](unified_fsm/eval/h3d_2250_20261229/catalog.json) | 104 个平地动作中 93 个通过并回切。3、11、22、30、41、47、53、61、63、85、87 未通过 |
| [综合回归](unified_fsm/eval/h3d_2250_20261229/test_unified_fsm.log) | 105 项通过。旧 F160 直行模式的 lab 初始偏航 +10° 和 flightB 初始偏航 0° 仍失败 |

## 入口与版本

| 入口 | 用途 |
|---|---|
| `./run.sh` | 主交付，默认 H3D 2250，支持 `--model` 覆盖 |
| `./unified_fsm/run.sh` | P3 独立入口，保留 D05 默认值 |
| `./run_legacy.sh` | 历史版 `as2w_fsm.py`，保留旧机环境路径和操作方式 |

[旧版说明](README.legacy.md) · [策略变更记录](unified_fsm/HISTORY.md)

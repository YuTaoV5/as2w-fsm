# SDK 部署版本和入口

## 1. 先认清要检查的文件

项目 [sdk-deploy](https://github.com/YuTaoV5/as2w-fsm/tree/sdk-deploy) 的 `config/layout.lock.json` 将每个机载文件映射到仓库源文件。先核对 `config/releases/<profile>/orin_release.json`、`field_receipt.json`、`assets.json`、`contract.json` 和 `deploy.yaml`。原资料库的工作站路径以 `$F = 04-部署/Orin-FactoryRC-r08/FSM03_REAL` 为起点。以下是 2026-12-31 快照，三个完整指纹见 `scripts/r08_snapshot.py`，缩写仅供定位。

| profile | 工作站或归档 | Orin 家目录下的项目路径 | scope、入口检查数 | 清单 / field_session / 回执 |
|---|---|---|---|---|
| glide_r2 | `$F/glide_return_v2/field` | `as2w_r08_fsm03_glide_r2_20261231` | fsm，57 | 2ce956f8 / 6f63ac45 / 2a11f009 |
| am7_board | 仓库组装的板端快照 | `as2w_r08_fsm03_am7_hw_20261231` | am7，59 | 0d25d981 / fbf69d1e / 879d1791 |
| am7_hw | `$F/am7_hw/field` | 与上行相同 | am7，59 | a79e9b58 / c1e24abd / 44d14ef3 |

两个 AM7 都叫 `H3D-2251-R08-FSM03-AM7-HW01`，且 am7.py 都以 `6fd91709` 开头。六个不同文件为 `field_session.py`、`net.py`、`assets/flat/contract.json`、`assets.json`、`orin_release.json`、`field_receipt.json`。以目标版本明确核验，不因名称一致选择替代版本。旧 `$F/field` 已发现 `runtime mismatch fsm.py`，不要运行 `START_FSM_R08_FSM03_REAL_KD1.cmd`。sim03 只供回放。

## 2. 本机复现和对照

在 SDK 仓库根目录执行。前两条只检查和组装本地文件。第三条不执行被查目录里的任何代码，也可直接检查原资料库的 field 文件夹。

```powershell
python -B manage.py check
python -B workstation/field.py am7_hw validate
python -B "$S\scripts\r08_snapshot.py" build/releases/am7_hw/field --expect am7_hw
python -B manage.py test --sim
```

- `r08_snapshot.py` 识别归档时三项指纹，再检查 release 的运行文件和 assets.json 下每项资产。54/56 是这两组条目之和。工作站启动器另核对库、发布清单、回执，合计 57/59。未知新版本需另核其发布证据，不自动加入白名单。仅目录存在、三项身份、回执 PASS、模型能加载都不足以证明实际运动通过。
- GLIDE-R2 的原工作站脚本在 `glide_return_v2/{build_field_hw.py,start_full.py,field_deploy.py,test_glide.py}`。AM7 对应 `am7_hw/{build_field_am7.py,start_full.py,field_deploy.py}`。新构建使用独立副本。源文件按预期字节生成后再计算 SHA。避免 Windows 文本模式改行尾或上传阶段再改字节。锁定版本不跑重签脚本来修复不一致。
- Python 3.13 工作站的复现版本见 requirements.txt。GLIDE-R2 用 `build/releases/glide_r2/replay.py 6`。sim03 用 `build/releases/sim03/tests/am7_run.py --matrix recorded` 和 `--matrix wide`。先通过 `manage.py prepare <profile>` 生成回放器。机载版与 sim03 的交接、菜单和保护逻辑不同。

## 3. 上板、只读和启动是不同操作

- `python -B manage.py bundle am7_hw` 只在本机生成 `build/orin/am7_hw.tar.gz`。检查归档、链接、逐文件散列和目标路径。用户要求上板后，`workstation/stage.py <profile>` 会直接通过 SSH 上传到独立的 `~/as2w_staging/` 下，**不等于安装或激活**。旧 H3 的 `scripts/stage.py` 默认只列计划。这两个同名工具不能混用。
- 安装需要明确目标和回退版本。先读仓库 `orin/README.md` 与实际部署器。不要覆盖当前活动目录或将 AM7 两版混装。断线后先查目标清单和是否完整，不能由工作站已构建推断板端在用哪版。暂存器不改绝对运行路径。
- 已装版本用 [无线清点](network.md) 对照现场三项身份。需要机载只读检查时在仓库用 `python -B workstation/field.py am7_board check`，版本参数必须与核实的板端版本一致。该入口核对工作站及远端文件并以 `--check` 读取 rt/lowstate、rt/lowcmd 和 CheckMode RPC，不创建电机写端，不执行 ReleaseMode。它不是完全被动监听。`--pose`、`--fsm-smoke`、`--am7`、无参数机载入口都不能当只读检查。
- `START_CONSOLE_LOCAL.cmd` 是本机调试。`START_CONSOLE.cmd` 通过 SSH 安装或运行网页并取日志。网页的 config/debug.json 调参不改真实运控。两个 `START_FSM_R08_FSM03_*` 现役入口分别为 `GLIDE_R2.cmd` 和 `AM7_HW.cmd` 后缀，可能直接交接电机，不能用来探测网络。AM7 入口选择 am7_hw，现场若仍是 am7_board 就应停止核对。不得绕过工作站入口或替用户输入 TAKEOVER。

## 4. 依赖与控制权证据

- r08 使用本机 Python FSM、Unitree SDK2 Python 的 HG IDL/CRC 与 Cyclone DDS，域 0、eth0，35 个状态槽中映射 16 轴。ONNX 推理走 libfsm_ort.so。早期 r03 为 C++ 接收桥的只读方案，不能用它判断 r08 是否有写端。原 r06 的 `~/as2w_r06.FEtSxd14` 仅是当时 py/、core/ 来源，优先查分支的 `orin/dependencies.lock.json`。
- 从项目目录核对 env.sh 的 CYCLONEDDS_HOME、PYTHONPATH、LD_LIBRARY_PATH。原生适配器链接到 `~/as2w_sdk_fsm_r03_82c10b89ffe5/libfsm_ort.so`，ORT 1.22.0 来自 `~/as2w_orin/deps/onnxruntime-linux-aarch64-1.22.0/lib`。AM7 额外读取 `~/as2w_am10_r1_20261230/AS2W-AnyMotion10-Orin-Deploy-r1` 及同级 shim/onnxruntime.py。shim 还需检查旧库兼容链接 `~/as2w_r08_fsm_20261230/libfsm_ort.so`。不要用桌面依赖替换板上 Python 3.8.10、NumPy 1.17.4 和 PyYAML 5.3.1。
- `CHECK_NOT_READY` 退出码 3。检查模式、写端、使能数、姿态误差、角速度及腿轮速度。重启后可能是原厂 ai 占用。不能把它解释为可直接写入或直接复位。即使 CHECK_READY 也只说明当次观测窗口条件满足。
- 复盘经当次授权的硬件入口时，若初态为 `('ai','1')`，查唯一原厂写端、趴姿、静止命令和 CRC，再查 FACTORY_RESTING、一次 RELEASE_REPLY、RELEASED、RELEASE_DISABLED_OK。空模式路径不应重复释放。核对 0 个其他写端、16 轴失能、RELEASED_OK、ATTACH、FSM_ARMED WAIT 的次序和唯一写端。记录每步失败点，不以重试、杀进程或强制切回原厂替代排查。
- 原厂遥控 HG 数据为 40 字节，报头 55 51，偏移 2 是小端 uint16，偏移 4 是 lx/rx/ry/L2/ly 五个小端 float。A、B、X 位分别为 0x0100、0x0200、0x0400。全零区和有效中立帧不能等同。A/B、Y、双足和七动作的转移条件见 [现场故障表](incidents.md)。

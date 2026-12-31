# Orin 文件结构与版本核对

## 先分清版本

现场读取过的目录均属于 Linux AArch64 用户 `unitree`。以下散列对应各自的 `orin_release.json`，文件数只统计项目文件，公共依赖另计。

| 本仓库版本 | 对应关系 | 项目文件 | SHA256 |
|---|---|---:|---|
| glide_r2 | 板端与工作站一致 | 61 | `2ce956f880174d12b0324b798b96fc1317c701730f557364e2cc911c5117d8f1` |
| am7_board | 板端现场快照 | 64 | `0d25d9810e3b2928a1a386e33b71f273b9b5cf529cd59628597794ce7da12660` |
| am7_hw | 工作站待复核修订 | 64 | `a79e9b58ac19f057874b6b8fc6cc9ad78a7b2d9406767d3e8740525635b1fa52` |
| sim03 | 本机回放和调试，不能组装硬件包 | 63 | `7c10d9a6e6cb3c3e6bc4d460d4cc191d879e5125fb64916f5b8ba116d54dd65c` |

两个 AM7 版本共用 `H3D-2251-R08-FSM03-AM7-HW01` 和同一目标路径。不同文件为 `field_session.py`、`net.py`、`assets/flat/contract.json`、`assets.json`、`field_receipt.json` 和 `orin_release.json`。工作站版补了模型重载暂停后重新采集反馈的逻辑。现场版的入口散列以 `fbf69d1e` 开头，工作站版以 `c1e24abd` 开头。根目录 AM7 硬件脚本选择工作站版，连接仍是旧版的板子时会因指纹不符退出。不要覆盖旧目录来消除差异。

## 目录怎样对应

```text
/home/unitree/
├─ as2w_r08_fsm03_glide_r2_20261231/     glide_r2
├─ as2w_r08_fsm03_am7_hw_20261231/       am7_board 或 am7_hw
│  ├─ field_session.py, env.sh, *.py       两个版本目录都带各自入口和模块
│  ├─ orin_release.json, field_receipt.json, assets.json
│  ├─ assets/                             模型、轨迹、映射与配置
│  ├─ glide_d.onnx, down_raw.txt
│  ├─ py/                                 SDK2 Python、Cyclone DDS Python
│  ├─ core/lib/libddsc.so → libddsc.so.0
│  └─ libfsm_ort.so → 共享推理适配器
├─ as2w_sdk_fsm_r03_82c10b89ffe5/libfsm_ort.so
├─ as2w_orin/deps/onnxruntime-linux-aarch64-1.22.0/lib/
├─ as2w_r08_fsm_20261230/libfsm_ort.so     AM7 shim 兼容路径
├─ as2w_am10_r1_20261230/
│  ├─ shim/onnxruntime.py
│  └─ AS2W-AnyMotion10-Orin-Deploy-r1/
└─ as2w_console/<内容散列前16位>/          控制台独立发布
```

- [目录映射](../config/layout.lock.json) 决定项目文件来源。[公共依赖](dependencies.lock.json)、[原生库](native/)、[C++ 源码](../src/native/ort_native.cpp)、[Python 兼容层](shim/onnxruntime.py) 和 [设备运行库](vendor/) 配套提供。机载环境记录为 Python 3.8.10、NumPy 1.17.4、PyYAML 5.3.1，ORT 1.22.0。系统 Python 和系统包不在压缩包内。工作站的 requirements.txt 不用于 Orin。
- [组包程序](bundle.py) 恢复相对符号链接。原生库、Python SDK、动态链接库和动作原包都按板端路径放置。不要把 Windows 上生成的 `field/` 当成独立可运行的 Orin 目录。
- 原控制台目录为 `as2w_console/b19cbf04c4f08b5c/`。原样六个文件和校验表在 [console_snapshot](console_snapshot/)，供追溯。本分支的 [console](../console/) 已适配可移植站点配置，上传控制台时按新内容生成独立目录。它不包含在运动归档中。

## 本机组包和离线检查

```powershell
python -B workstation/field.py glide_r2 validate
python -B manage.py bundle glide_r2
tar -tf build/orin/glide_r2.tar.gz
```

要核对原板七动作，使用 `am7_board`。复核工作站修订才选 `am7_hw`。归档均以用户家目录为相对根，并附 `<版本>.sha256`。应在空目录解包并运行 `sha256sum -c <版本>.sha256`，不要直接向现有家目录解压。相对目录供核对，运行时仍使用原绝对路径。

## 工作站连接配置

无设备时跳过本节。将 [模板](../config/site.example.json) 复制为 `config/site.json`，只填本站值，不写密码。此文件由 Git 忽略。

| 字段 | 填写内容 |
|---|---|
| interface、workstation_ip、workstation_ssid | Windows WLAN 适配器别名、当前 IPv4 与 SSID |
| orin_ip、orin_ssid | 板载 wlan0 当前 IPv4 与 SSID。两端可用不同频段 |
| robot_peer、robot_source | Orin 访问机器内部对端时的目的地址和 eth0 源地址 |
| known_hosts_alias、ed25519_sha256 | 经独立核对的主机别名或地址、同一主机的 ED25519 指纹，含 SHA256 前缀。别名须已存在于工作站的 ~/.ssh/known_hosts |

[host.py](../workstation/host.py) 在连接前校验工作站 WLAN 和主机密钥，远端校验用户、架构、SSH 两端、wlan0 和 eth0。暂存和控制台需要已配置的非交互 OpenSSH 登录。分支不配置路由，也不保存 SSH 私钥。

| 操作 | 实际影响 |
|---|---|
| `python -B workstation/stage.py glide_r2` | 可选。上传到新的 `~/as2w_staging/glide_r2.XXXXXXXX`，验证压缩包和散列。不安装、不启动、不覆盖。中断时只留下未验完的暂存目录 |
| `python -B manage.py console --orin` | 通过 SSH 安装独立网页并转发到本机 18731，读取板端日志和调试档。仿真仍在电脑运行 |
| `python -B workstation/field.py glide_r2 check` | 核对现有板端路径与清单，再执行机载只读检查。需要实际连接 |
| 根目录两个 `START_FSM_*.cmd` | 硬件候选启动入口。确认后可能释放原厂控制和发送电机目标。不能用来测试网络或打开网页 |

## 现场版的已知差异

AM7 硬件候选沿用了原项目去除高度检查、GYRO_MAX 为 60 的实现。STAND 选中后松开并满足静稳条件会自动执行，无须再次按 A。动作期间只处理 X。现场入口与离线原包的检查、按键及回站流程不可互相替代。历史板端原包对拍未过 1e-4，详见 [验证范围](../docs/VERIFICATION.md)。不要根据目录一致或离线回站判断真机可用。X 可能导致卸力，SSH 断开或 Ctrl+C 均不保证停机。

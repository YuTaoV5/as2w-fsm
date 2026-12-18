# AS2-W CPRO 五策略遥控状态机

本分支保存 1216v3 的源码、模型和离线验证入口。正式部署目录未改动。**仅限预检**，v449 合同为 motion_gate=CLOSED、hardware_enabled=false。原始 field_session 和 trial 脚本包含接管及运动路径，不能作为测试脚本直接执行。编译或审计成功不代表获准上机。

## 从哪里开始

|路径|用途|
|---|---|
|deploy/robots/as2w/common/as2w_publish.cpp|五策略状态机，读取 LowState 的 wireless_remote，处理状态转换、输入超时、保护和目标发布|
|deploy/robots/as2w/{risev64m23000,glide,land,fsall16_kd1,v449}|五个策略控制器|
|models/、config/|五张 ONNX、对应部署合同、站立轨迹及关节映射|
|tools/|原始 1216v3 会话与试验脚本、CPRO 环境辅助工具。网络工具会修改主机配置，离线测试不调用|
|boot_pad/|DualSense 绑定检查、输入活性、启动观察器、手动交接预演、单写者租约和合成测试|
|dds/|接收间隔与退出诊断、DDS 生命周期候选补丁。依赖 SDK 版本，未默认应用|
|REFERENCE.sha256|29 个源文件与运行资产的原版比对清单|
|SHA256SUMS|本目录文件完整性清单，不含自身|

## 离线验证

在独立目录使用 CPRO Ubuntu、CMake 3.16+、C++17、yaml-cpp、Unitree SDK2、ONNX Runtime C++ SDK。厂商 SDK、共享库和设备绑定文件由现场环境提供。SDK2 和 ORT 路径按实际安装位置设置。以下步骤不释放原厂控制权。

~~~sh
cd cpro
sha256sum -c SHA256SUMS
sha256sum -c REFERENCE.sha256
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=/root/unitree_sdk2_install -DONNXRUNTIME_ROOT=/root/ort122
cmake --build build -j3
(cd build && ctest --output-on-failure)
sh boot_pad/test.sh
~~~

CTest 只执行 --offline-audit。boot_pad/test.sh 运行合成输入及 UBSan 测试。live.sh 与 endpoints.sh 只编译观测程序，可设置 AS2W_SDK2_PREFIX。不要将只读观察器输出直接接入运动 RPC。原厂遥控与蓝牙手柄是不同输入源，根目录 gamepad.py 用于仿真。

## 状态与限制

原厂遥控 A 请求四足站立，START 对应 FSALL16 平地分支，B 对应双足起身及滑行，Y 对应落地或趴下，X 对应紧急阻尼。策略 5 由 L1 持续按住触发，模型为 v449 L28 m150 与 DOWN6 m100。进入策略 5 后还要经过内部专家选择。原版包含强制入口，轮速或姿态不稳定时释放 L1 会直接回固定站姿。该路径缺少半阶停车验收。当前不包含可自动接管的蓝牙服务。

## 来源和验证范围

发布器、v449 控制器与两个脚本来自 1216v3 本地缓存。共用控制器从旧板厂商归档按哈希恢复，落地权重使用匹配的 1216v3 V1.3 备份。清单 29 项与 085744 会话记录逐项相同，另核对了 field_session 脚本。辅助头文件、SDK 诊断程序与重建的 CMake 不在历史清单内。未声称重新构建的二进制与原版逐字节相同。

已在隔离 CPRO Ubuntu 目录编译并通过离线五阶段审计。监督器合成测试 1727 项检查和 34 个启动场景通过。未测试真实运动、蓝牙自动接管或断电恢复。历史文档中的临时目录仅作为背景。此次新增目录不包含现场日志、手柄绑定身份、账号、私钥或现场测试结果文件。禁止把绑定值、调试日志或采样数据提交到仓库。

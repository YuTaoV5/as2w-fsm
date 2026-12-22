# 交接包：k1012_m120（DRY_RUN_ONLY，x86 离线草稿）

> **本包不是 READY，不是实机部署许可。** 源包 `SIM_ONLY / motion_gate=CLOSED / hardware_enabled=false`；
> 本包按 `1.交付方编译测试_20261203` 模板做成独立源码树 + x86 证据 + 启动工程存根，
> **没有 CPRO 构建、CPRO dry-run、现场会话验证或任何机器人动作**。
> 仅作为部署方复核/归档草稿；禁止申请运动、禁止把状态字段改成 READY。

## 1. 一页身份

| 项 | 值 |
|---|---|
| package_status | **`DRY_RUN_ONLY`**；`hardware_enabled=false`，`hardware_runtime_certified=false` |
| policy_id / deploy_name | `k1012_m120` / `k1012_m120` |
| 主模型 | `tree/models/k1012_m120/policy.onnx`（源文件 `v454r2.onnx` 原字节） |
| 主模型 SHA256 | `f4e580e7f91d2120b90413b4ac7c8f99e819cfb02bb372f9482e44a72c8571c2` |
| model_version | `as2w-k1012-m120-unified-sim-only-r1` |
| 版本识别 | 认 ONNX SHA256 与 `MANIFEST.json`，不要只凭文件名 `v454r2.onnx` / `policy.onnx` |
| 源包 | `AS2W-K1012-m120-Unified-SIM_ONLY-r1.zip` SHA256 `2d15eddf78f01fbd5ccfed4ea8bb22698b00962fb92e334f04d3c65e994cdbd5` |
| 源包副本 | `tree/models/k1012_m120/provider_reference/` 保存原始 r1 完整快照与原 ZIP，未改写 |
| 基线源码树 | Y22 交付草稿树 + 新增独立 `k1012_m120` peer；树指纹 `base_tree.sha256_manifest=965652edcc7f3ee732e7ee23b4ded323a4c94a73af25aedd8a12efc126c0998a` |

`policy_id=k1012_m120` 是本包的部署草稿标识，不改写训练 checkpoint/policy 的原名或身份。
主模型源 v454r2 为 provider manifest 中的 `policy_id=wrap_F120_k500`；两者不是同一命名体系。

## 2. 模板结构

- `tree/`：完整冻结 cpp_deploy-as2w 源码，含独立新 CMake/控制器/replay/publisher 分支、模型、canonical map。
  不包含 ARM64 预编译二进制。附 `README-K1012-M120-DEPLOY.md` 说明合同与复现命令。
- `kit/`：由模板 `构建部署包.py --kit-only` 生成后按本策略编辑。两个入口 `启动_USB.cmd` / `启动_WiFi.cmd`，
  `deploy.txt` 第 1 行为 `k1012_m120`。**本 kit 是 fail-closed 的只预检存根**：入口 `-go` 和
  `run_outdoor_session.ps1 -ConfirmMotion` 在任何 HDC/网络/会话调用前退出 3；无双击/自动运动路径。
  `.ps1` UTF-8 BOM+CRLF；`.cmd` ASCII+CRLF。它没有配套已安装的 CPRO `run_k1012_m120_field_session.sh`，
  所以不得声称一键 dry-run 已可用，见 `kit/README_本模型启动与测试内容.md`。
- `evidence/`：x86 编译、CTest、audit、详细 C++ parity、环境/哈希、模板构建日志。见 §4。
- `MANIFEST.json` / `SHA256SUMS.txt` / 本文件：按模板机器可读合同、逐文件哈希与人读摘要。
- 包外同名 `.tar.gz.sha256` 才是外层整包 SHA256 的权威 sidecar（本文件不能自指外层归档哈希）。

## 3. 模型组成与部署合同

| 项 | 内容 |
|---|---|
| 平地 / 下楼 | 源包声明保留 v449 原版；自动路由为原合一模型内部路由，C++ 不另选场景 |
| 上楼 | K1012 m120（源包 `reference/policy.onnx` SHA `b8258567…f404c4e017`，仅离线参考/对拍用） |
| 输入 → 输出 | `obs[1,342] + memory[1,4]` → `action[1,16] + next_memory[1,4]`，float32，50 Hz |
| 观测 | 6×57 最新在前；gyro×0.25、projected gravity、整形 cmd×1.0、q−default（轮 q 位置清零）、
  实测有符号 dq×0.05（轮 dq 保留）、上一拍 raw ONNX 输出。起始六帧重复首帧，memory/last_raw/整形指令 = 0 |
| raw action 反馈 | 回填下一帧的是 **乘 ratio/clip 之前的 ONNX 输出**，不是已缩放目标 |
| 包装 | 腿 hip 与四轮 ×0.5、thigh/calf ×1.0；整体 clip ±100；腿目标 = 参考站姿 + 0.25×scaled；
  轮 dq 目标 = 10×scaled。等价 raw 有效尺度 hip .125 /其他腿 .25 /轮 5。不得再套 native参考模型单位转换 |
| 增益 | 腿 kp55/kd2；轮 kp0/**kd1**。kd1 是源 v449-FSM wrapper 的 **诊断**合同；K1012 原生上楼训练轮 **kd2**。未对齐、未认证 |
| memory | 初值 `[0,0,0,0]`；每拍原样回填 `next_memory`；分支切换保持历史和记忆，不重采路由 flag |
| 指令包线 | `vx[-0.8,+1.2]`（非对称）、`vy±0.4`、`wz±0.8`；加速 4/3/6、减速 5/3/6；
  `projected_gravity_z > -0.53` 或 sensor age >50 ms 等离线守卫 |
| 减速 | **未加入额外自动减速/提前感知**；不按 router/memory 状态人为降速，保留当前 m120 原始命令能力 |

合同是 `models/k1012_m120/deploy.yaml`、`k1012_m120_controller.{hpp,cpp}` 和 publisher K1012_M120 分支的
部署层重述，**不是** provider 签署的 `actual_runtime_flags`。接口对拍通过不等于运动验收。

## 4. 本次独立完成的 x86 离线验证

构建机：P3（x86_64 Linux，g++13.3.0，CMake3.28.3）；ORT `/tmp/ort` 1.23.2；SDK2 `/tmp/sdk2_install`。
没有连接 CPRO/HDC/机器人；没有运行 field session。

| 项 | 结果 | 原始证据 |
|---|---|---|
| 参考模板构建打包 | 构建/CTest/audit passed；因缺模板格式 sim2sim，状态按规则落为 DRY_RUN_ONLY（builder rc=6） | `evidence/reference_builder.log` |
| x86 configure/build | passed；publish 3,023,032 B SHA `20eb803d…69c32fef`；replay 172,112 B SHA `c6b932e7…01aea8f` | `evidence/x86_build.log`, `x86_environment.txt` |
| CTest | **2/2** `k1012_m120-startup-audit`、`k1012_m120-replay-parity` | `evidence/x86_ctest.log` |
| offline audit | rc0；含 `HIP FRAME: map hip sign=1`、factory stand 审查、`AS2W_K1012_M120 AUDIT PASS`、`AUDIT PASS` | `evidence/x86_audit.log` |
| C++ oracle tape parity | PASS；378 帧/5 场景，0 skipped；误差见下 | `evidence/x86_parity_detail.log`, `parity.json` |
| 源码收包/模型对拍 | 原 r1 ZIP/ONNX SHA 复核一致；运行原 `verify.py`：flat/down 改 0/256、up 改 256/256，PASS | `evidence/source_r1_verify.log` |

### parity 数值（独立 Python oracle → C++）

| 量 | max abs | 门限 |
|---|---:|---:|
| obs 342 | 1.788e-7 | 1e-5 |
| raw ONNX action | 4.709e-6 | 1e-5 |
| wrapper scaled action | 2.354e-6 | 1e-5 |
| memory input / output | 0 / 7.451e-9 | 1e-5 |
| leg q target | 3.576e-7 | 1e-5 |
| wheel dq target（端到端） | 2.360e-5 | **5e-5** |
| wrapper/postprocess 公式（相对 C++ raw） | 4.768e-7 | 1e-6 |

说明：轮目标是 wrapper-scaled 的 10 倍（对 raw 有效 5 倍），所以 raw 的 1e-5 跨 ORT 版本 ULP 预算在轮目标端到端为 5e-5；
wrapper 公式本身另测 ≤1e-6，未用放宽门限掩盖公式错。tape/oracle 在 Windows Python3.13 / numpy2.4.2 / ORT1.32.0
生成，P3 C++ 链接 ORT1.23.2，存在小幅跨运行时浮点差异。`gains errors=0`、`action echo errors=0`。
5 场景：`flat_zero`、`flat_envelope`（非对称最大/反向、横移、转向、加减速、姿态扰动）、
`down_timer_seed`（-25→…→0）、`up_route_seed`（正 timer 40）、`up_route_varied`（[59,16,0,0]）。
正/负记忆是 oracle seed 的回放状态，用于覆盖分支与原样回填；**不是新的完整闭环自动路由验收**。
`wrapper_saturation_rows=0`，clip 分支由 C++ 合同审计检查，不由这 378 行覆盖越界饱和。

### 未做的验证 / 不能写成 READY

1. 源包是 SIM_ONLY，`hardware_runtime_certified=false`，没有经过认证的硬件 `actual_runtime_flags`；轮 kd1/kd2 差异未解决。
2. **没有新的 N/P/W closed-loop sim2sim 原始 trace**；`MANIFEST.sim2sim.status=missing`。源包旧 JSON 只作为 provider 历史证据
   保留在 `provider_reference`，本包不重写成 passed，也不冒充本次实跑。
3. 没有 CPRO ARM64 编译/CTest/audit/parity/dry-run，没有 HDC 传输、没有 ReleaseMode/SelectMode/LowCmd，没有任何运动许可。
4. 没有验证实机稳定性/高速上楼/左右对称/停车恢复/完整下楼梯新能力；原包有限结果只可作诊断参考。
5. 启动工程是安全存根，不是已验证的一键会话；`-go` 一律拒绝。不要用其他版本的启动器绕过。

源包旧证据（仅 provider 自报，不是本次验收）：`provider_reference/evidence/audit_full_m120.json` 18 组 ×6 次。
只读汇总：最严无辅助行命令（v1.2）登顶 long 0/6、lab 4/6、wide 5/6，合计 **9/18**；
assist=True 分支在检测到路由后把外部命令降至 .32，合计 16/18，**不得作为默认能力**。
`gate_k500_120.json` 的 `promotable=false`。原报告另有“满杆 1.2 持续指令”与 “long 0/6”等边界；详见源 README/provider files。
本包未以这些旧结果扩大能力声明。楼梯姿态/流程引用官方楼梯步态基准 §2–§4（root ≈0.39 m、pitch ±32°、
单轮 4–7 cm、周期 0.43–0.57 s、轮持续滚动），仅作域边界说明，不表示本策略过该姿态带。

## 5. 部署方复核顺序（只读）

1. 把外层 `.tar.gz` 与 sidecar `.sha256` 放同目录，先算归档 SHA；解出的唯一顶层目录应为
   `deploy_k1012_m120_20261222_DRY_RUN_ONLY/`。
2. 核对 `MANIFEST.json`：schema=`as2w-deploy-package/1`、`package_status=DRY_RUN_ONLY`、model SHA 为本包
   `f4e580…71c2`、`sim2sim.status=missing`、`build.map_rel=config/unitree58_measured.map`。
3. 在包根按 `SHA256SUMS.txt` 逐文件核对哈希（不含清单自身）。本包已做 SHA256SUMS 自检，结果在 evidence review。
4. 查看 `evidence/x86_{build,ctest,audit}.log`、`x86_parity_detail.log`、`x86_environment.txt` 与 `parity.json`；
   应见审计 4 个 PASS 标记，不得把生成日志的通用 warning/旧徽标当作新策略身份。
5. 核对 canonical map `tree/config/unitree58_measured.map` SHA `f33fcae4…cde598c`、所有 hip sign=+1；
   树内 `config/` 不再保留 historical hip−1 map 副本（只读权威库中的历史标记未改动）。
6. 核对 `kit/deploy.txt` 第一行、PowerShell BOM、cmd ASCII/CRLF、`-go` 拒绝；只读静态审查即可。
7. **停止在复核/预检；本包不能申请运动，也没有可用的 CPRO 部署。** 若要继续，交回交付方解决 §4 阻塞、
   新 policy_id/revision、重新双引擎与证据后另发包。

## 6. 回滚/边界

本包未修改原始 r1 ZIP、原始权重目录、Y22 旧草稿、canonical CPRO/厂商源码或任何现役部署；
没有在机器人/CPRO 写入，故无现役回滚步骤。冻结源码中的旧策略分支原样保留用于追溯，
本次仅对新 `AS2W_K1012_M120` option 构建负责；不要把本包源码树合并覆盖 canonical。

任何让机器人运动的操作（包括现场用原厂遥控器按键）必须先说明具体动作并取得现场人员**当次**明确同意。
`Ctrl+C` 不是运动急停；只认原厂 X 键或物理急停。本包不授权任何此类操作。

# dr199 + landing hold（55/2 + 轮 kd1）一键启动（本机 Windows → CPRO USB）

> **独立部署**：CPRO 上 `/root/as2w_dr199_landing_wkd1_20261215`，
> 不修改 `/root/as2w_deploy`，也不修改旧的 55/2 根 `/root/as2w_dr199_landing_20261212`。
>
> 本机双击默认 = **dry-run 预检**（不 ReleaseMode、不启动 publisher、不发运动）；
> 运动会话必须双击 `一键启动-运动会话.cmd`，并输入 `GO`。

## 0. 本次唯一变更

相对 2026-12-12 成功那版（腿 55/2、轮 0/2）：

| 项 | 12-12 成功版 | 本次 |
|---|---|---|
| 腿 kp/kd（policy） | 55/2 | **55/2（不变）** |
| 轮 kd（policy） | 2 | **1** |
| `deploy.yaml` 轮 damping | 2.0 | **1.0** |
| 腿 `deploy.yaml` damping | 2.0 | 2.0（不变） |
| landing hold 腿 | 200/4→55/2 | **不变** |
| landing hold 轮 | 0/0.5 | **不变**（没有改） |
| A 起身 | 200/4，轮 0/0.5 | **不变** |
| frame 60 / 0.8/1.2/0.5 时序 | 不变 | **不变** |
| ONNX / map / reference / 观测动作顺序 | 不变 | **不变** |

> ⚠️ dr199 训练合同是腿 55/2、轮 0/2；本次把**轮 kd 2→1**，是运行时增益变更，
> 按新 revision 看待。已过 CTest/audit，但**没有新的 sim2sim/真机结论**。
> 如果你要的是“landing hold 轮 0.5→1”，这个版本**没有改**（需要明确再说）。

## 1. 环境

- CPRO USB：`hdc list targets -v` 看到 `0123456789ABCDEF USB Connected`；
- 机器人上电、网线插在 CPRO `eth0` 或 `eth1`（启动器自动选有 `carrier=1` 的口），机器人趴下（prone，四 calf ≈ −2.7）；
- 换网口时：同一 `192.168.123.100/24` 只应留在一个口，旧口 IP 要删掉，否则路由可能仍走旧口；
- 自带 `hdc\hdc.exe` + `libusb_shared.dll`。

## 2. 双击（预检）

```
一键启动-dr199-landing.cmd
```

会：

1. 同步 `remote\run_dr199_landing_field_session.sh` / `_trial.sh`；
2. 检查独立二进制 `ce21d81a…`；
3. 跑 `run_dr199_landing_field_session.sh dr199-dry-run 20`：
   - audit / `HIP FRAME sign=1` / `DR199 AUDIT PASS ... legs 55/2 wheels 0/1`；
   - LowState、`mode_machine=2`、16 轴 mode=0、prone calf gate；
4. **不 ReleaseMode、不启动 publisher、不发 LowCmd**；
5. 日志回拉到 `logs\field_sessions\...`。

## 3. 运动会话

双击：

```
一键启动-运动会话.cmd
```

输入 `GO` 后，用原厂遥控器：

- `A` = factory 200/4 起身；
- `B` = 同帧接管，一次后空翻；
- frame 60（1.2 s）landing hold 接管：200/4 目标混合 0.8 s + 保持 1.2 s + 0.5 s 回 55/2；
- **DOWN 约 2.5 s 完成，2.5 s 前不要按 A**；
- `A`（2.5 s 后）= brake；`Y` = squat；`X` = 急停/卸力。

场地：前方 1.5 m、两侧 1 m、头顶无物；一人 X + 物理急停，一人遥控。
**停止运动只能靠 X / 物理急停，Ctrl+C 不是运动急停。**

## 4. 部署事实

| 项 | 值 |
|---|---|
| CPRO 独立根 | `/root/as2w_dr199_landing_wkd1_20261215` |
| 构建 | `build-dr199-wkd1` |
| 二进制 | `ce21d81abcfa31ffe30ea5fdf8e327d5752004dead737f94206f445d0dc387f4` |
| CTest | `dr199-startup-audit` / `dr199-replay-parity` 2/2 pass |
| landing 单测 | all checks passed |
| offline audit | `DR199 AUDIT PASS ... legs 55/2 wheels 0/1`；`HIP FRAME sign=1`；`AUDIT PASS` |
| 旧 55/2 根 | `/root/as2w_dr199_landing_20261212` 未动（binary `ec15b66d…`） |
| canonical | `/root/as2w_deploy` 未动（binary `13d04824…`） |
| 本机 dry-run | **2026-12-15 20:31 通过**（LowState 1070、mode_machine=2、CheckMode name=ai、fsm=ai_damping；logs/field_sessions/20261215-203118_dr199-dry-run） |
| 真机运动 | **未执行** |

## 5. 回滚

独立根可整体删除：

```bash
rm -rf /root/as2w_dr199_landing_wkd1_20261215
```

原 `/root/as2w_deploy` 与旧 55/2 根不受影响。停止运动用 `X` / 物理急停。

## 6. 注意

- 本次新二进制用独立树的 `deploy/robots/as2w/common/as2w_publish.cpp`（`482e7821…`，含 DR199 分支）；
  **不要**用 `/root/as2w_deploy` 当前 canonical common（`61d6129b…`，无 DR199）重编；
- 55/2 + 轮 kd1、旧 55/2、55/1 三个根是不同 revision，**不要混用二进制/脚本**；
- 首次真机建议只做 A 起身，确认站姿后再 B；轮 kd1 的落地行为未在真机验证。

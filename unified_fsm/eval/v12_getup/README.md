# V12 getup integration evidence (2026-12-28, SIM_ONLY)

- 包：`AS2W_RL_v12_SIM.zip`（SHA `706d2ad3…`，来自 `S8_live_audit/rc2`）；`REPORT.md` / `DETAILS.md` / `frozen12.json` / `SHA256SUMS.txt` / 原 `control12.cpp` 随附。
- FSM 运行副本：`../../rc2_v12/`（`selected.pt`, `righting.py`, `landing.py`, `contact11.py`, `compliance.npz`, `policy_v10.npz`, `control12_fsm.cpp`, `build_v12_fsm.sh`）；驱动 `../../v12_getup.py`。
- `verify_v12_5of5.log`：5/5 PASS（FSM F160 world、自动 guard→PASSIVE→V12→FACTORY_STAND→15 ticks→同权重重接）：
  - flat roll150 v454：14.32 s，peak .791，speed 2.20，wheel 5.38，over .0013，retry 0，up .999，z .436；
  - flat roll180 v454：14.32 s，peak .791，speed 2.20，wheel 5.38，over .0012；
  - flat natural ctrl_200（满 W+转 0.8）：9.64 s，peak .836，speed 2.71，wheel 7.19，over 0；
  - lab natural v454（满 W 上台阶摔）：6.44 s，peak .771，speed 2.42，wheel 6.16，over .0056；
  - wide natural A500（满 W）：14.40 s，peak .916，speed 4.29，wheel 6.88，over 0；全部 retry 0/fault 空、up≈1.0、z .435–.448、FS 15 ticks。
- `test_unified_fsm_91_ok_2_fail.log`：综合测试 **91 OK / 2 FAIL**（2 FAIL 仍为原有 F160 `lab +10°`/`flightB` 楼梯回归，未放宽）；S8 getup 测试已替换为 V12（READY upright 直接 FS、PASSIVE→u 6.28 s、8 启动 & 0 取消、CLI smoke、自动 roll150 14.32 s / ctrl_200 9.64 s / lab 6.44 s、W3 自动重接、FS 按 k 切 w3l_3500、F160 前进唤醒）。V12 端口 wide 对拍（V12_WIDE_COMPAT=1）行 0–3 与 `v12_A.csv` 一致（6.52/6.28/14.20/15.32 s）。
- 未包含：原包 1920 例全矩阵（本机只做 FSM 集成矩阵 5 例 + 测试）；V12 仍大量依赖高台阶/轮速/越界保护（见 REPORT.md：ABC 1637/1920=85.26% 站稳；11 cm 台阶 114/217；S8 已被替换但同样未真机放行）。**SIM_ONLY；不可真机。**

# WLAN、身份和板端版本

## 站点配置只留在本机

本技能与 sdk-deploy 的 `config/site.example.json` 使用相同字段。已配置的工作站优先复用经独立核对的站点。新电脑从模板建立私有文件，切勿把模板空值、其他用户的 IP 或 SSH 信任当成自己的。默认技能路径为 `$HOME\.codex\as2w-orin\site.json`。仓库自带程序单独读取 `config/site.json`，此文件由 Git 忽略。两份都存在时先比对，冲突则先核实，不能自动覆盖。

```powershell
# 在 sdk-deploy 根目录。仅当默认私有配置不存在时创建空模板。
$P = Join-Path $HOME '.codex\as2w-orin\site.json'
if (-not (Test-Path -LiteralPath $P)) {
    [void][IO.Directory]::CreateDirectory((Split-Path $P))
    Copy-Item -LiteralPath config/site.example.json -Destination $P
}
netsh wlan show interfaces
Get-NetIPAddress -InterfaceAlias WLAN -AddressFamily IPv4
```

| 字段 | 如何核实 |
|---|---|
| interface、workstation_ip、workstation_ssid | Windows 当前 WLAN 别名、唯一首选 IPv4、实际 SSID。2026-12-31 电脑与 Orin 都在 2.4 GHz，早期电脑用过 5 GHz。脚本只匹配指定站点 |
| orin_ip、orin_ssid | Orin 管理网的 wlan0 地址与 SSID。DHCP 可能变化，先经可信通道核实 |
| robot_source、robot_peer | Orin eth0 源和机内对端。仅用于检查路由，不能当作无线 SSH 目标 |
| known_hosts_alias、ed25519_sha256 | 工作站已信任的 ED25519 主机别名和完整 SHA256 指纹。旧站点使用有线别名固定同一块板子，别名与无线目标可不同 |

将可信站点填入私有 JSON，禁止放入账号密码、密钥或令牌。2026-12-31 工作站公钥已在该 Orin 的 authorized_keys 登记，此事实只适用于原设备。主机密钥验证与用户免密登录是两个步骤。缺记录或指纹变化时用独立可信通道核实，不自动接纳新主机，不关闭严格校验。

若本机已有经核实的私有文件，可从仓库根指定 `python -B "$S\scripts\wifi.py" --offline --site config/site.json`。分支自带工作站工具只读仓库配置。原 r06 导入技能时只读默认私有路径，需在该处保留同一份已核实站点。

## 逐层定位

```powershell
python -B "$S\scripts\wifi.py" --offline
# 仅在请求无线核查时才执行下面的联网步骤
python -B "$S\scripts\wifi.py"
python -B "$S\scripts\wifi.py" --inventory --expect am7_board
```

- `--offline` 校验本站配置和本机 known_hosts，不打开套接字。常规模式使用 Paramiko 从指定无线地址握手、固定 ED25519，不登录。两者均不证明板端控制权。可显式指定可信的 `--site config/site.json`。原有 `--source` 和 `--orin` 是地址断言，不能覆盖已固定的站点。
- `--inventory` 需要 Windows OpenSSH 非交互密钥登录。核对 unitree、aarch64、实际 SSH 两端、wlan0 SSID、eth0 内网与默认路由，读取 uptime、依赖及两目录的发布清单、入口和回执哈希。仅运行固定只读系统命令，不导入机载代码。检查指定版本时加 `--expect glide_r2`、`--expect am7_board` 或 `--expect am7_hw`。不指定版本时，即使显示 missing 或 unrecognized 也只代表清点完成。三项匹配后仍要核对全包和实际入口。
- 旧工作站 r08 启动器调用 `Orin-FactoryRC-r06/host.py`。它依赖安装版技能的 `wifi.verify(src,dst)` 和 `wifi.ALIAS`，使用默认私有站点。看到 `WLAN … Orin ED25519 verified` 表示身份通过。分支版使用 `workstation/host.py` 及仓库私有配置。不要把旧工作站专用路径、密钥或地址提交到 Git。

## 掉线与重启

1. 连接超时、10035 或 ping 丢包不能单独证明关机。看本机接口、SSID、源 IP、路由与主机指纹。原 AIC8800 USB 网卡现场仅支持 2.4 GHz。历史上 ARP 可见但返回路径失败，静态邻居试验未解决，已撤销。原诊断在资料库 `04-部署/Orin-WiFi-AIC8800-20261230/README.md`。
2. 无线不可达时停止新的运动或重复上传。用户限定无线就不切换有线。经许可的独立维护通道可只读核对 `iw dev wlan0 link`、`ip -s neigh show dev wlan0`、返回路线、地址和防火墙来源限制。仅在确认无控制任务且另获网络变更授权时才考虑一次重连。保留机内 eth0、默认路由、DNS 和防火墙。
3. 上线后重新核对 uptime、版本、控制权和遥控状态。检查末尾是否缺 TX_CLOSED、只有 TELEM 或 NUL 填充。保留原始文件并比对终端日志。不要把重启后的 ai 当作先前会话已正常退出。

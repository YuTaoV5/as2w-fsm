"""Common Windows WLAN and SSH identity check. No private credentials in source."""
import base64
import hashlib
import ipaddress
import json
import re
import shlex
import socket
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def settings():
    path=ROOT/"config/site.json"
    if not path.exists():
        raise RuntimeError("请先按 orin/README.md 配置本机 config/site.json")
    cfg=json.loads(path.read_text(encoding="utf-8-sig"))
    for name in ("workstation_ip","orin_ip","robot_peer","robot_source"):
        ipaddress.IPv4Address(cfg[name])
    for name in ("known_hosts_alias","interface"):
        if not re.fullmatch("[a-zA-Z0-9_.-]{1,100}",cfg[name]):raise ValueError(name)
    for name in ("workstation_ssid","orin_ssid"):
        if not cfg[name] or not cfg[name].isprintable():raise ValueError(name)
    if not re.fullmatch(r"SHA256:[A-Za-z0-9+/]{43}",cfg["ed25519_sha256"]):
        raise ValueError("ed25519_sha256")
    return cfg


def wireless():
    import paramiko
    c=settings()
    probe=("$ErrorActionPreference='Stop'; [Console]::OutputEncoding=[Text.Encoding]::UTF8; "
           "Get-NetIPAddress -InterfaceAlias '"+c["interface"]+"' -AddressFamily IPv4 | "
           "Where-Object AddressState -eq Preferred | ForEach-Object IPAddress; "
           "netsh wlan show interfaces | Select-String '^\\s*SSID\\s*:' | "
           "ForEach-Object {($_.Line -split ':',2)[1].Trim()}")
    seen=subprocess.check_output(["powershell.exe","-NoProfile","-NonInteractive","-Command",probe],
                                 timeout=20).decode("utf-8-sig").splitlines()
    src,dst=c["workstation_ip"],c["orin_ip"]
    if seen != [src,c["workstation_ssid"]]:raise RuntimeError("WLAN / SSID 不符")
    keys=paramiko.HostKeys(str(Path.home()/".ssh/known_hosts"))
    pinned=keys.lookup(c["known_hosts_alias"])
    if not pinned or "ssh-ed25519" not in pinned:raise RuntimeError("缺少可信的 Orin 主机记录")
    with socket.create_connection((dst,22),timeout=7,source_address=(src,0)) as sock:
        with paramiko.Transport(sock) as transport:
            transport.get_security_options().key_types=("ssh-ed25519",)
            transport.start_client(timeout=8)
            key=transport.get_remote_server_key()
            digest=base64.b64encode(hashlib.sha256(key.asbytes()).digest()).decode().rstrip("=")
            if key!=pinned["ssh-ed25519"] or c["ed25519_sha256"]!="SHA256:"+digest:
                raise RuntimeError("Orin 主机身份不符")
    return src,dst


def remote_guard():
    c=settings()
    return """set -eu
umask 077
test "$(id -un)" = unitree
test "$(uname -m)" = aarch64
test "$(echo "$SSH_CONNECTION" | cut -d' ' -f1,3,4)" = "%s %s 22"
iw dev wlan0 link | grep -Fq -- %s
ip -4 route get %s | grep -Fq 'dev eth0 src %s '
"""%(c['workstation_ip'],c['orin_ip'],shlex.quote('SSID: '+c['orin_ssid']),c['robot_peer'],c['robot_source'])

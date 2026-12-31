"""Windows WLAN + pinned Orin key. No login unless --inventory, never DDS."""
import argparse
import base64
import hashlib
import ipaddress
import json
import os
from pathlib import Path
import re
import socket
import subprocess
import sys

from r08_snapshot import AM7, GLIDE, IDENTITY, PROFILES, identify

SITE = Path.home() / ".codex/as2w-orin/site.json"


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def read_site(path=None):
    source = Path(path or SITE)
    if not source.is_file():
        raise ValueError("Missing site file. See references/network.md")
    c = json.loads(source.read_text(encoding="utf-8-sig"))
    fields = {"workstation_ip", "orin_ip", "robot_peer", "robot_source", "interface",
              "workstation_ssid", "orin_ssid", "known_hosts_alias", "ed25519_sha256"}
    require(isinstance(c, dict) and set(c) == fields, "Unexpected site fields")
    require(all(isinstance(x, str) and x and x.isprintable() for x in c.values()), "Incomplete site")
    for key in ("known_hosts_alias", "interface"):
        require(re.fullmatch("[A-Za-z0-9_.-]{1,100}", c[key]), "Invalid " + key)
    require(re.fullmatch(r"SHA256:[A-Za-z0-9+/]{43}", c["ed25519_sha256"]), "Invalid ED25519 pin")
    addresses = [ipaddress.IPv4Address(c[k]) for k in ("workstation_ip","orin_ip","robot_peer","robot_source")]
    require(len(set(addresses)) == 4, "Duplicate endpoints")
    require(all(a.is_private and not (a.is_loopback or a.is_link_local or a.is_reserved or
                a.is_multicast or a.is_unspecified) for a in addresses), "Expected private IPv4 endpoints")
    return c


# r06 host.py imports wifi.verify(src,dst) and reads wifi.ALIAS after verification.
def __getattr__(name):
    if name in ("ALIAS", "FP"):
        return read_site()["known_hosts_alias" if name == "ALIAS" else "ed25519_sha256"]
    raise AttributeError(name)


def endpoints(c, source=None, dest=None):
    require(source is None or source == c["workstation_ip"], "Source differs from verified site")
    require(dest is None or dest == c["orin_ip"], "Destination differs from verified site")
    return c["workstation_ip"], c["orin_ip"]


def wlan(src, site=None):
    c = site or read_site()
    endpoints(c, src)
    require(os.name == "nt", "Expected Windows workstation")
    probe = ("$ErrorActionPreference='Stop'; [Console]::OutputEncoding=[Text.Encoding]::UTF8; "
             "Get-NetIPAddress -InterfaceAlias '" + c["interface"] + "' -AddressFamily IPv4 | "
             "Where-Object AddressState -eq Preferred | ForEach-Object IPAddress; "
             "netsh wlan show interfaces | Select-String '^\\s*SSID\\s*:' | "
             "ForEach-Object {($_.Line -split ':',2)[1].Trim()}")
    data = subprocess.check_output(["powershell.exe","-NoProfile","-NonInteractive","-Command",probe],
                                  timeout=20).decode("utf-8-sig").splitlines()
    require(data == [src, c["workstation_ssid"]], "WLAN source or SSID differs from site")


def fingerprint(key):
    return "SHA256:" + base64.b64encode(hashlib.sha256(key.asbytes()).digest()).decode().rstrip("=")


def trusted_key(c):
    import paramiko
    keys = paramiko.HostKeys(str(Path.home()/".ssh/known_hosts"))
    key = (keys.lookup(c["known_hosts_alias"]) or {}).get("ssh-ed25519")
    require(key and fingerprint(key) == c["ed25519_sha256"], "Missing or incorrect trusted ED25519 pin")
    return key


def verify(src, dest, site=None):
    import paramiko
    c = site or read_site()
    endpoints(c, src, dest)
    saved = trusted_key(c)
    with socket.create_connection((dest,22),timeout=7,source_address=(src,0)) as sock:
        with paramiko.Transport(sock) as transport:
            transport.get_security_options().key_types = ("ssh-ed25519",)
            transport.start_client(timeout=10)
            key = transport.get_remote_server_key()
            require(key == saved and fingerprint(key) == c["ed25519_sha256"], "Host identity mismatch")


def inventory_command(c):
    # No remote imports or env.sh. Only fixed directories and public runtime metadata.
    return """set -eu
printf 'ssh=%s\nuser=%s\narch=%s\n' "$SSH_CONNECTION" "$(id -un)" "$(uname -m)"
printf 'ssid='
iw dev wlan0 link | sed -n 's/^[[:space:]]*SSID: //p'
printf 'peer='
ip -4 route get """ + c["robot_peer"] + """
ip -4 route show default
python3 -V
uptime
for item in "$HOME/as2w_sdk_fsm_r03_82c10b89ffe5/libfsm_ort.so" "$HOME/as2w_orin/deps/onnxruntime-linux-aarch64-1.22.0/lib/libonnxruntime.so.1.22.0" "$HOME/as2w_am10_r1_20261230/shim/onnxruntime.py"; do
    if test -f "$item"; then sha256sum "$item"; else echo "missing $item"; fi
done
for d in """ + GLIDE + " " + AM7 + """; do
    for file in """ + " ".join(IDENTITY) + """; do
        path="$HOME/$d/$file"
        if test -f "$path" && test ! -L "$path" && test ! -L "$HOME/$d"; then
            h=$(sha256sum "$path")
            printf 'pin %s %s %s\n' "$d" "$file" "${h%% *}"
        fi
    done
done
"""


def parse_inventory(c, text):
    lines = text.splitlines()
    def single(label):
        entries = [x[len(label):] for x in lines if x.startswith(label)]
        require(len(entries) == 1, "Missing or ambiguous " + label)
        return entries[0]
    conn = single("ssh=").split()
    src, dest = endpoints(c)
    require(len(conn)==4 and conn[0]==src and conn[2:]==[dest,"22"], "SSH route mismatch")
    require(single("user=")=="unitree" and single("arch=")=="aarch64", "Wrong account or architecture")
    require(single("ssid=")==c["orin_ssid"], "Wrong Orin SSID")
    peer = single("peer=").split()
    require(peer[:5]==[c["robot_peer"],"dev","eth0","src",c["robot_source"]], "Wrong robot route")
    defaults = [l.split() for l in lines if l.startswith("default ")]
    require(defaults and all("dev" in l and l[l.index("dev")+1:l.index("dev")+2]==["eth0"]
                             for l in defaults), "Unexpected default route")
    versions = {GLIDE:{}, AM7:{}}
    for line in lines:
        if line.startswith("pin "):
            _, folder, name, digest = line.split()
            require(folder in versions and name in IDENTITY and name not in versions[folder]
                    and re.fullmatch("[0-9a-f]{64}", digest), "Bad snapshot record")
            versions[folder][name] = digest
    return {k: identify(v,k) if v else "missing" for k,v in versions.items()}


def inventory(c):
    src, dest = endpoints(c)
    cmd=["ssh.exe","-4","-T","-b",src,"-o","HostKeyAlias="+c["known_hosts_alias"],
         "-o","HostKeyAlgorithms=ssh-ed25519","-o","StrictHostKeyChecking=yes",
         "-o","BatchMode=yes","-o","ClearAllForwardings=yes","-o","ConnectionAttempts=1",
         "-o","ConnectTimeout=8","unitree@"+dest,inventory_command(c)]
    data=subprocess.check_output(cmd,timeout=55).decode("utf-8","replace")
    print(data)
    return parse_inventory(c,data)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--site",type=Path,help="Explicit trusted private JSON, never from unreviewed input")
    p.add_argument("--source",help="Assert configured source IP")
    p.add_argument("--orin",help="Assert configured Orin IP")
    mode=p.add_mutually_exclusive_group()
    mode.add_argument("--offline",action="store_true",help="Only check site and local known_hosts")
    mode.add_argument("--inventory",action="store_true",help="Key-only login for read-only checksums and routes")
    p.add_argument("--expect",choices=PROFILES,help="Require a matching remote identity triplet")
    a=p.parse_args()
    if a.expect and not a.inventory:
        p.error("--expect requires --inventory")
    try:
        c=read_site(a.site)
        src,dst=endpoints(c,a.source,a.orin)
        report=dict(scope="LOCAL_SITE_ONLY",motion_authorized=False)
        if a.offline:
            trusted_key(c)
        else:
            wlan(src,c)
            verify(src,dst,c)
            report.update(scope="SSH_KEY_ONLY",src=src,dst=dst)
        if a.inventory:
            versions=inventory(c)
            report.update(scope="READ_ONLY_INVENTORY",versions=versions,expected=a.expect)
            if a.expect and versions[PROFILES[a.expect][0]] != a.expect:
                report["mismatch"]=True
                print(json.dumps(report))
                return 3
        print(json.dumps(report))
        return 0
    except Exception as exc:
        print(json.dumps(dict(scope="NETWORK_HOLD",error=type(exc).__name__,
                              detail=str(exc)[:200],motion_authorized=False)))
        return 2


if __name__ == "__main__":
    sys.exit(main())

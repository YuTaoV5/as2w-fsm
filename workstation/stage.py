"""Optionally copy one verified archive into a fresh, inactive Orin directory."""
import argparse
import re
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from workstation import host
from orin.bundle import package
from src.project import PROFILES, require, sha


def unpack(profile, checksum):
    """No user-supplied paths. Use a new directory even if this revision exists."""
    require(profile in PROFILES[:3] and re.fullmatch("[a-f0-9]{64}", checksum),
            "unexpected archive identity")
    return """base="$HOME/as2w_staging"
test ! -L "$base"
mkdir -p "$base"
dest=$(mktemp -d "$base/%s.XXXXXXXX")
cd "$dest"
printf 'Staging directory: %%s\\n' "$dest"
cat >bundle.tar.gz
echo '%s  bundle.tar.gz' | sha256sum --quiet -c -
tar --no-same-owner -xzf bundle.tar.gz
sha256sum --quiet -c '%s.sha256'
printf 'STAGED_ONLY %%s\\n' "$dest"
""" % (profile, checksum, profile)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("profile", choices=PROFILES[:3])
    args = parser.parse_args()
    path = package(args.profile)
    src, dst = host.wireless()
    command = host.remote_guard() + unpack(args.profile, sha(path))
    ssh = ["ssh.exe", "-4", "-T", "-b", src,
           "-o", "HostKeyAlias=" + host.settings()["known_hosts_alias"],
           "-o", "HostKeyAlgorithms=ssh-ed25519", "-o", "StrictHostKeyChecking=yes",
           "-o", "BatchMode=yes", "-o", "ClearAllForwardings=yes",
           "-o", "ConnectTimeout=8", "-o", "ServerAliveInterval=5",
           "-o", "ServerAliveCountMax=2", "unitree@" + dst, command]
    with path.open("rb") as stream:
        subprocess.run(ssh, stdin=stream, check=True)


if __name__ == "__main__":
    main()

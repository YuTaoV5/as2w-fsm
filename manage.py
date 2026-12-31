"""Project CLI. Routine commands are offline. No hardware takeover command here."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

from src.project import ROOT, PROFILES, build, verify, validate_yaml, require, prepare_idl
from src.registry import tasks, register_flat


def run(script,*args):
    subprocess.run([sys.executable,"-B","-X","utf8",str(script),*args],cwd=ROOT,check=True)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    commands=p.add_subparsers(dest="command",required=True)
    commands.add_parser("list",help="List registered tasks and model files")
    commands.add_parser("show").add_argument("id")
    commands.add_parser("check",help="Verify frozen files without SDK, GPU, SSH or motion")
    commands.add_parser("prepare").add_argument("profile",choices=PROFILES)
    commands.add_parser("register-flat").add_argument("id")
    commands.add_parser("console").add_argument("--orin",action="store_true")
    suite=commands.add_parser("test",help="Offline local suite")
    suite.add_argument("--sim",action="store_true")
    suite.add_argument("--idl",action="store_true",help="In-memory Unitree messages, needs desktop Cyclone DDS")
    commands.add_parser("bundle").add_argument("profile",choices=PROFILES[:3])
    args=p.parse_args()
    if args.command=="register-flat":
        register_flat(args.id)
        return
    table=tasks()
    if args.command=="list":
        for item in table.values():
            print(f"{item['id']:14} {item['label']:12} {item['button']:12} {item['weights']}")
    elif args.command=="show":
        require(args.id.casefold() in table,"Unknown task. Run manage.py list")
        print(json.dumps(table[args.id.casefold()],ensure_ascii=False,indent=2))
    elif args.command=="check":
        verify()
        print(len(table),"registered tasks")
    elif args.command=="prepare":
        print(build(args.profile))
    elif args.command=="bundle":
        from orin.bundle import package
        print(package(args.profile))
    elif args.command=="console":
        verify()
        build("glide_r2")
        build("sim03")
        run(ROOT/"console/models.py")
        run(ROOT/"console/start.py",*([] if args.orin else ["--local"]))
    elif args.command=="test":
        verify()
        for key in PROFILES:
            validate_yaml(key)
        run(ROOT/"tests/test_project.py")
        run(ROOT/"console/models.py")
        run(ROOT/"console/test_console.py",*(["--sim"] if args.sim else []))
        if args.idl:
            prepare_idl()
            run(build("glide_r2")/"test_glide.py")
        if args.sim:
            run(build("glide_r2")/"replay.py","1")

if __name__=="__main__":
    try:
        main()
    except (OSError,ValueError,KeyError,ImportError,subprocess.CalledProcessError) as exc:
        sys.exit(f"ERROR: {exc}")

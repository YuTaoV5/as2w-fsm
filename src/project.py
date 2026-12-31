"""Assemble pinned releases from the shared source tree. No SSH or DDS imports."""
from __future__ import annotations

import ast
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import shutil
import tempfile

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / "build"
BANK = "AS2W-AnyMotion10-Orin-Deploy-r1"
PROFILES = ("glide_r2", "am7_board", "am7_hw", "sim03")
MAP = "f33fcae4d72e353efdb3d9b727b131fa72965890b9c5f97be14b1d58c3de598c"


def require(ok, message):
    if not ok:
        raise ValueError(message)


def unique(pairs):
    require(len(pairs) == len(dict(pairs)), "duplicate JSON key")
    return dict(pairs)


def read(path):
    return json.loads(path.read_bytes(), object_pairs_hook=unique)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def child(root, name):
    rel = PurePosixPath(name)
    require(name and not rel.is_absolute() and ".." not in rel.parts and
            "\\" not in name and ":" not in name, f"invalid path: {name}")
    path = root / rel
    require(root.resolve() in path.resolve().parents and not path.is_symlink(), f"outside root: {name}")
    return path


def layout():
    return read(ROOT / "config/layout.lock.json")


def verify_release(lock, key):
    r = lock["profiles"][key]
    files = r["files"]
    def load(rel):
        return read(child(ROOT, files[rel]))
    m = load("orin_release.json")
    require(m["policy_id"] == r["policy_id"] and m["accepted_scopes"] == r["scope"], key)
    hashes = lock["hashes"]
    for rel, h in m["runtime"].items():
        require(hashes[files[rel]] == h, f"{key} runtime: {rel}")
    for rel, h in load("assets.json").items():
        require(hashes[files["assets/" + rel]] == h, f"{key} assets: {rel}")
    for name, attr in [("assets.json","assets_sha256"), ("field_session.py","field_transport_sha256"),
                       ("assets/flat/contract.json","contract_sha256")]:
        require(hashes[files[name]] == m[attr], f"{key}: {name}")
    contract = load("assets/flat/contract.json")
    flags = contract["actual_runtime_flags"]
    require(flags["policy_id"] == m["policy_id"], "policy ID mismatch")
    require(flags["state_sign"] == flags["target_sign"] == [1]*16, "16 axis signs")
    require(hashes[files["assets/unitree58_measured.map"]] == MAP, "axis map")
    if key != "sim03":
        receipt = load("field_receipt.json")
        require(receipt["orin_release_sha256"] == hashes[files["orin_release.json"]] and
                receipt["contract_sha256"] == m["contract_sha256"] and
                receipt["policy_id"] == m["policy_id"] and [receipt["scope"]] == r["scope"]
                and receipt["result"] == "PASS", f"{key}: receipt mismatch")
    return hashes[files["orin_release.json"]]


def verify_orin():
    snapshot = ROOT / "orin/console_snapshot"
    index = snapshot / "FILES.sha256"
    require(sha(index)=="b19cbf04c4f08b5cf378fbc6e77668579b2135f38e2ea7270b5610e878a69dd3",
            "Orin console version mismatch")
    for line in index.read_text(encoding="utf8").splitlines():
        expected, name = line.split("  ", 1)
        require(sha(child(snapshot,name))==expected, f"Orin console snapshot: {name}")
    deps = read(ROOT / "orin/dependencies.lock.json")
    for section, pins in deps.items():
        for rel, expected in pins.items():
            if rel == "core/lib/libddsc.so":
                require(expected == pins["core/lib/libddsc.so.0"], "libddsc link")
                continue
            path = (ROOT / "orin/native/libfsm_ort.so" if rel == "libfsm_ort.so" else
                    child(ROOT / "orin/vendor" / section, rel))
            require(sha(path) == expected, f"Orin dependency changed: {rel}")


def verify():
    lock = layout()
    require(set(lock["profiles"]) == set(PROFILES), "unknown release set")
    for name, expected in lock["hashes"].items():
        require(sha(child(ROOT,name)) == expected, f"changed: {name}")
    for key in PROFILES:
        print(key, verify_release(lock,key), flush=True)
    verify_orin()
    bank = ROOT / "weights/anymotion10"
    lines = (bank / "SHA256SUMS").read_text(encoding="utf-8").splitlines()
    require(len(lines) == 71, "AnyMotion inventory size")
    seen = set()
    for line in lines:
        h, name = line.split("  ",1)
        require(name not in seen and sha(child(bank,name)) == h, f"AnyMotion: {name}")
        seen.add(name)
    actual = {p.relative_to(bank).as_posix() for p in bank.rglob("*")
              if p.is_file() and p.name != "SHA256SUMS" and "__pycache__" not in p.parts}
    require(seen == actual, "AnyMotion extra or missing files")
    print(f"OK  {len(lock['hashes'])} project pins, 71 bank files, Orin dependency pins")


def install(src, dest, expected):
    """Reuse an identical file. Refuse to overwrite edits in a prepared tree."""
    dest.parent.mkdir(parents=True, exist_ok=True)
    require(not dest.is_symlink() and ROOT in dest.resolve().parents, f"bad build path: {dest}")
    if not dest.exists():
        with tempfile.NamedTemporaryFile(dir=dest.parent, delete=False) as tmp:
            with src.open("rb") as inp:
                shutil.copyfileobj(inp, tmp)
        try:
            require(sha(Path(tmp.name)) == expected, f"input changed: {src}")
            os.replace(tmp.name, dest)
        finally:
            Path(tmp.name).unlink(missing_ok=True)
    require(sha(dest) == expected, f"build drift: {dest}. Move the old build aside first.")


def build(key):
    require(key in PROFILES, "unknown release")
    lock = layout()
    verify_release(lock,key)
    base = BUILD / "releases" / key
    files = lock["profiles"][key]["files"]
    for dest, name in files.items():
        install(child(ROOT,name), child(base/"field",dest), lock["hashes"][name])
    if key in ("sim03","am7_board","am7_hw"):
        for name,h in lock["hashes"].items():
            if name.startswith("weights/anymotion10/"):
                install(child(ROOT,name), child(BUILD/"交付包"/BANK,name.split("/",2)[2]),h)
    # Historical offline harnesses resolve field/ relative to their own location.
    support = {"sim03":["am7_run.py"],"glide_r2":["test_glide.py","replay.py","parent.json"]}
    for name in support.get(key,[]):
        dest = base / "tests" / name if key=="sim03" else base/name
        install(ROOT/"sim"/name, dest, lock["hashes"]["sim/"+name])
    return base


def prepare_idl():
    """Reuse only the Unitree package. The ARM Cyclone wheels must stay off desktop sys.path."""
    pins = read(ROOT/"orin/dependencies.lock.json")["runtime"]
    for name, digest in pins.items():
        if name.startswith("py/unitree_sdk2py/"):
            install(child(ROOT/"orin/vendor/runtime", name),
                    child(ROOT/"local/windows-sdk", name[3:]), digest)


def validate_yaml(key):
    import yaml
    root = build(key)/"field"
    flags = read(root/"assets/flat/contract.json")["actual_runtime_flags"]
    require(yaml.safe_load((root/"assets/flat/params/deploy.yaml").read_bytes()) == flags,
            f"{key}: YAML differs from runtime flags")


def model_defs():
    """Read the frozen Python literals without loading any controller."""
    code = (ROOT/"src/runtime/net.py").read_text(encoding="utf8")
    node = next(n for n in ast.parse(code).body if isinstance(n,ast.Assign)
                and getattr(n.targets[0],"id","")=="MODEL")
    return ast.literal_eval(node.value)

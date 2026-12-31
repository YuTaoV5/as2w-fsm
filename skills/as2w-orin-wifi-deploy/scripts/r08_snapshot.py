"""Identify the archived r08 versions by content, without running their code."""
import argparse
import hashlib
import json
from pathlib import Path, PurePosixPath
import sys

# Values copied from sdk-deploy 5cc1c48. Match the release first, never just policy_id.
GLIDE = "as2w_r08_fsm03_glide_r2_20261231"
AM7 = "as2w_r08_fsm03_am7_hw_20261231"
IDENTITY = ("orin_release.json", "field_session.py", "field_receipt.json")
PROFILES = {
    "glide_r2": (GLIDE, "fsm", (
        "2ce956f880174d12b0324b798b96fc1317c701730f557364e2cc911c5117d8f1",
        "6f63ac45f8d9af4342f47408d9a869cf6bf73b44738116f90ba47d993544883c",
        "2a11f009853b59c13198de3ef7d582bd20aa9e9aa35ce6aebb6a9d4b5d015d0e")),
    "am7_board": (AM7, "am7", (
        "0d25d9810e3b2928a1a386e33b71f273b9b5cf529cd59628597794ce7da12660",
        "fbf69d1e37cecdf831c67f5bd6c234ebf4ecf2296c425c3311a6fecf5e83e5fb",
        "879d17919185d1101bcfab5472ca8fa27bbae919f63f3642418c662d01364e00")),
    "am7_hw": (AM7, "am7", (
        "a79e9b58ac19f057874b6b8fc6cc9ad78a7b2d9406767d3e8740525635b1fa52",
        "c1e24abd85b152f9f44648e0a4ca10aea22ba0a1606abc5c6ba9c8b417971419",
        "44d14ef38c6e7ac431685a812d2dd9cb37d1f3318ca31c286d27ce0ed9e22beb")),
}
LEGACY = "1ff86fa618844b65b9c955477075f0d787de8b490da715ee3a52c183d75a60fe"


def identify(files, directory=None):
    pins = tuple(files.get(name) for name in IDENTITY)
    for key, (folder, _, expected) in PROFILES.items():
        if pins == expected and directory in (None, folder):
            return key
    if pins[0] == LEGACY:
        return "legacy_kd1"
    return "unrecognized"


def digest(root, name):
    rel = PurePosixPath(name)
    path = root / rel
    if rel.is_absolute() or ".." in rel.parts or "\\" in name or ":" in name:
        raise ValueError("unsafe path in manifest")
    if path.is_symlink() or not path.resolve().is_relative_to(root):
        raise ValueError("unexpected file link: " + name)
    return hashlib.sha256(path.read_bytes()).hexdigest()


def inspect(root, expect=None):
    root = root.resolve(strict=True)
    pins = {name: digest(root, name) for name in IDENTITY}
    key = identify(pins)
    issues = []
    checked = 0
    if key == "legacy_kd1":
        issues.append("obsolete KD1 archive; do not start")
    elif key not in PROFILES:
        issues.append("unknown or mixed release, entry and receipt")
    if expect and key != expect:
        issues.append("expected " + expect)
    if key in PROFILES or key == "legacy_kd1":
        release = json.loads((root / IDENTITY[0]).read_bytes())
        if key in PROFILES and release["accepted_scopes"] != [PROFILES[key][1]]:
            issues.append("scope mismatch")
        for name, expected in release["runtime"].items():
            checked += 1
            if digest(root, name) != expected:
                issues.append("runtime mismatch " + name)
        if digest(root, "assets.json") == release["assets_sha256"]:
            for name, expected in json.loads((root / "assets.json").read_bytes()).items():
                checked += 1
                if digest(root, "assets/" + name) != expected:
                    issues.append("asset mismatch " + name)
        else:
            issues.append("cannot trust assets.json")
    return dict(scope="LOCAL_FILES_ONLY", version=key, identity=pins,
                runtime_and_asset_entries=checked, issues=issues, motion_authorized=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("field", type=Path, help="assembled field folder, not config/releases")
    parser.add_argument("--expect", choices=PROFILES)
    args = parser.parse_args()
    try:
        report = inspect(args.field, args.expect)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(json.dumps(dict(scope="INVALID", reason=str(exc), motion_authorized=False)))
        return 2
    print(json.dumps(report, indent=2))
    return 3 if report["issues"] else 0


if __name__ == "__main__":
    sys.exit(main())

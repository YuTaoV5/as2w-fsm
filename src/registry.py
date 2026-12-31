"""Discover tasks without importing a network or opening a robot session."""
from __future__ import annotations

import ast
import json
import re
from .project import ROOT, child, layout, model_defs, read, require, sha

TASKS = ROOT/"config"/"tasks"
EXTRA = ROOT/"weights"/"custom"


def menu():
    source = ROOT/"src/overrides/am7_hw/am7.py"
    tree = ast.parse(source.read_text(encoding="utf8"))
    node = next(s.value for s in tree.body if isinstance(s, ast.Assign)
                and getattr(s.targets[0],"id","")=="MENU")
    return {k.value:v.elts[1].value.replace(" ","") for k,v in zip(node.keys,node.values)}


def config_path(item,profile):
    return item["config"].replace("{profile}",profile)


def tasks():
    models = model_defs()
    lock = layout()
    lookup = lock["profiles"]["glide_r2"]["files"]
    table, drivers, clips = {}, set(), set()
    buttons = menu()
    for file in sorted(TASKS.glob("*.json")):
        item = read(file)
        k = item["id"]
        require(re.fullmatch("[A-Za-z0-9_-]{1,48}",k) and k.casefold() not in table, f"duplicate/invalid task: {k}")
        driver = item["driver"]
        require(driver in models or driver=="anymotion", f"unknown driver: {driver}")
        if driver=="anymotion":
            clip = item["clip"]
            key = item["button"].replace("Down","↓").replace("Up","↑").replace("Left","←").replace("Right","→")
            require(type(clip) is int and key==buttons.get(clip) and clip not in clips, f"AM menu mismatch: {clip}")
            clips.add(clip)
            expected = f"weights/anymotion10/models/{clip:03d}/policy.onnx"
        else:
            require(driver not in drivers, f"duplicate driver: {driver}")
            drivers.add(driver)
            original, _, _, output, _ = models[driver]
            require(output==item["output"],f"output mismatch: {k}")
            expected = lookup["glide_d.onnx" if driver=="glide" else "assets/"+original]
        require(expected==item["weights"], f"wrong active model: {k}")
        for name in (expected, config_path(item,"glide_r2")):
            require(name in lock["hashes"] and child(ROOT,name).is_file(), f"missing source: {name}")
        table[k.casefold()] = item
    require(clips==set(buttons) and drivers==set(models),"incomplete registry")
    if EXTRA.exists():
        for p in sorted(EXTRA.glob("*/task.json")):
            item = read(p)
            require(p.parent.name==item["id"] and p.parent.name.casefold() not in table, f"duplicate: {p}")
            require(item["driver"]=="flat" and item["scope"]=="sim_only", "unsupported candidate")
            require(item["weights"]==f"weights/custom/{p.parent.name}/policy.onnx" and
                    item["config"]==f"weights/custom/{p.parent.name}/deploy.yaml","candidate path")
            for name in ("policy.onnx","deploy.yaml","contract.json"):
                require(sha(p.parent/name)==item["sha256"][name],f"candidate changed: {name}")
            table[item["id"].casefold()]=item
    return table


def register_flat(folder):
    """One immutable local folder per new policy. Never replace a frozen alias."""
    import sys
    sys.path.insert(0,str(ROOT/"console"))
    import models
    from .project import build
    build("sim03")
    p=child(EXTRA,folder)
    require(p.parent==EXTRA and p.name==folder and p.is_dir() and not p.is_symlink(),
            "use a direct child of weights/custom")
    for name in ("policy.onnx","deploy.yaml","contract.json"):
        require(child(p,name).is_file(),f"missing: {name}")
    require(folder.casefold() not in tasks(),"task already exists")
    models.inspect_extra(p,models.config(models.FLAT))
    item=dict(id=folder,driver="flat",scope="sim_only",weights=f"weights/custom/{folder}/policy.onnx",
              config=f"weights/custom/{folder}/deploy.yaml",label=folder,entry="STAND",state="FLAT",
              button="B",input="obs[1,560]",output="actions",
              sha256={name:sha(p/name) for name in ("policy.onnx","deploy.yaml","contract.json")})
    with (p/"task.json").open("x",encoding="utf8") as out:
        json.dump(item,out,ensure_ascii=False,indent=2)
    print("Registered local MuJoCo candidate",folder)

"""Export run5/run7 stunt checkpoints (iter>=1050) to actor_weights.npz for CPU scan."""
import glob
import os
import numpy as np
import torch

ROOT = "/home/robot/as2w-stunt-mimic-20261210/dr_sideflip"
OUT = "/home/robot/as2w_fsm/stunt_scan"
os.makedirs(OUT, exist_ok=True)

for run in ("run5", "run7"):
    for pt in sorted(glob.glob(f"{ROOT}/{run}/**/model_*.pt", recursive=True)):
        it = int(pt.rsplit("model_", 1)[1].split(".")[0])
        if it < 1050:
            continue
        ck = torch.load(pt, map_location="cpu", weights_only=False)
        sd = ck.get("actor_state_dict") or ck.get("model_state_dict")
        if sd is None:
            print("SKIP no sd", pt, flush=True)
            continue
        npz = {}
        for k, v in sd.items():
            if k.startswith("mlp."):
                p = k.split(".")
                npz[f"mlp_{p[1]}_{p[2]}"] = v.detach().numpy().astype(np.float32)
        dst = f"{OUT}/{run}_{it}.npz"
        np.savez(dst, **npz)
        print(dst, os.path.getsize(dst), flush=True)

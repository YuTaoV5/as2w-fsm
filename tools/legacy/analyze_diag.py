#!/usr/bin/env python3
"""Compare backflip landing diagnostics on the 500-tick CSV."""
import csv
import sys

import numpy as np


def load(path):
    rows = list(csv.DictReader(open(path, encoding="utf-8")))
    out = {k: np.array([float(r[k]) for r in rows]) for k in rows[0] if k != "state"}
    out["state"] = [r["state"] for r in rows]
    return out


def metrics(path, i0=60):
    d = load(path)
    up = d["upright"]
    gx = d["gx"]
    z = d["z"]
    tau = np.stack([d[f"tau{i}"] for i in range(16)], axis=1)
    n = len(up)
    after = slice(i0, n)
    g = gx[after]
    zz = z[after]
    # pitch zero crossings over the post-landing window
    s = np.sign(g - np.median(g))
    zc = int(np.sum(s[:-1] * s[1:] < 0))
    dur = (n - i0) * 0.02
    # last time |gx| > 0.03 (about 1.7 deg) after landing
    bad = np.where(np.abs(g) > 0.03)[0]
    last_bad = (bad[-1] * 0.02) if len(bad) else 0.0
    windows = []
    for a, b in ((0, 50), (50, 100), (100, 150), (150, 250), (250, 400)):
        seg = tau[i0 + a:i0 + b, :12]
        windows.append((round(float(np.sqrt(np.mean(seg ** 2))), 2),
                        round(float(np.max(np.abs(seg))), 1)))
    peaks = np.max(np.abs(tau[i0:, :12]), axis=0)
    return {
        "up_min_after": round(float(up[after].min()), 4),
        "up_end": round(float(up[-1]), 4),
        "z_max": round(float(z.max()), 3),
        "z_range_after": (round(float(zz.min()), 3), round(float(zz.max()), 3)),
        "vlin_land": round(float(d["vlin"][i0]), 3),
        "vang_land": round(float(d["vang"][i0]), 3),
        "pitch_p2p": round(float(g.max() - g.min()), 3),
        "zero_crossings": zc,
        "freq_hz": round(zc / 2.0 / dur, 3),
        "last_abs_gx_gt_003_s": round(float(last_bad), 2),
        "tau_rms_peak_1s": windows,
        "tau_peak": [round(float(x), 1) for x in peaks],
    }


if __name__ == "__main__":
    for p in sys.argv[1:]:
        m = metrics(p)
        print(p)
        for k, v in m.items():
            print(f"  {k}: {v}")

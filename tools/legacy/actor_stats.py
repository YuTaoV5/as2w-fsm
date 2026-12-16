import numpy as np, os

def elu(x): return np.where(x > 0, x, np.expm1(np.minimum(x, 0)))

class A:
    def __init__(self, p):
        d = np.load(p); self.w=[d[f"mlp_{i}_weight"] for i in (0,2,4,6)]; self.b=[d[f"mlp_{i}_bias"] for i in (0,2,4,6)]
    def __call__(self, o):
        h=o
        for i in range(3): h=elu(h@self.w[i].T+self.b[i])
        return h@self.w[3].T+self.b[3]

rng=np.random.default_rng(0)
obs=rng.uniform(-1,1,(2000,57)).astype(np.float32)
for f in ("run5_1050","run7_1125","run7_1325","run7_1349"):
    a=A(f"/home/robot/as2w_fsm/stunt_scan/{f}.npz")
    out=a(obs)
    print(f, "mean|a|", round(float(np.abs(out).mean()),4), "max|a|", round(float(np.abs(out).max()),3), "std", round(float(out.std()),4))

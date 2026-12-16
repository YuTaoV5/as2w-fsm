#!/usr/bin/env python3
"""Torch-free reference implementation of the deployed flip actor (mean action).

The rsl_rl checkpoint stores a 3-layer ELU MLP: 57 -> 512 -> 256 -> 128 -> 16.
`actor_weights.npz` holds the same tensors exported to float32, so a deployment
side without torch can reproduce the policy exactly.

    from actor_numpy import Actor
    actor = Actor("model/actor_weights.npz")
    action = actor(obs57)          # float32 (16,) or (N,16)

Contract: input is the 57-dim observation from runtime/CONTRACT.md (phase triple
in slots 6:9); output is the raw 16-dim action *before* residual clamping.
"""
import numpy as np


def _elu(x):
    return np.where(x > 0, x, np.expm1(np.minimum(x, 0)))


class Actor:
    def __init__(self, weights_npz):
        d = np.load(weights_npz)
        self.w = [d[f"mlp_{i}_weight"].astype(np.float32) for i in (0, 2, 4, 6)]
        self.b = [d[f"mlp_{i}_bias"].astype(np.float32) for i in (0, 2, 4, 6)]

    def __call__(self, obs):
        h = np.asarray(obs, dtype=np.float32)
        single = h.ndim == 1
        if single:
            h = h[None, :]
        for i in range(3):
            h = _elu(h @ self.w[i].T + self.b[i])
        out = h @ self.w[3].T + self.b[3]
        return out[0] if single else out


if __name__ == "__main__":
    import sys

    a = Actor(sys.argv[1] if len(sys.argv) > 1 else "model/actor_weights.npz")
    g = np.load("replay/golden_vectors.npz")
    err = float(np.abs(a(g["obs"]) - g["action"]).max())
    print(f"actor_numpy vs golden action: max|d|={err:.2e}")
    raise SystemExit(0 if err <= 1e-5 else 1)

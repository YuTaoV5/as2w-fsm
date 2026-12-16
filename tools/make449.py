"""v449 = v448 + a RELAXED gate for the new front-wheel-deceleration entry.

Findings from P3 GUI logs + instrumented sim of v448 (diag_stair_fail.py):
  * real gamepad forward stick carries small vy (0.04-0.18) / wz (<=~0.2); the graph's
    `possible = level & direct` gate (|vy|<0.08, |wz|<0.12, |roll|<0.13, |pitch|<0.14)
    rejects those -> soft path (and hit path) never fire; driving slowly with L2
    (vx~0.44, stick straighter, small impact tilt) passes -> "only L2 climbs".
  * at 0.85-1.2 m/s the first step contact makes the body pitch > 8 deg and the front
    wheels only drop to ~0.27-0.35 (norm) instead of <0.26 (drop447 cap) / <0.17
    (impact434 threshold), so neither hit434 nor soft447 fires; the `level` gate also
    fails during the push.
This patch leaves the ORIGINAL path (hit434/keep434/impact434 -> eitherBlock -> ready
-> possible -> cand) untouched, and gives the new entry its own, relaxed feasibility
gate:
    drop449    = min(front) < min(0.60*avg434, 0.40)
    softHit449 = steadyMoving447 (avg434>0.08 & |vx-vx[t-5]|<0.04) & drop449
    softOK449  = (|wz|<0.45 & |vy|<0.30) & (|roll|<0.30 & |pitch|<0.60)
    softCand449 = softHit449 & ready & softOK449
    cand       = (beforeRear | softCand449) & rearOk        (cand/downstream unchanged)
Steady |vx-vx[t-5]|<0.04 still blocks braking/accel transients; readiness still
requires vx[t-5]>0.17 & cool<1; rearOk / alignFront / pivot / hold / resume / cool
are all unchanged.
"""
import sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
import onnx
from onnx import helper as H
from onnx import numpy_helper as N
import numpy as np

src = str(sys.argv[1]) if len(sys.argv) > 1 else str(ROOT / "policies" / "v448.onnx")
dst = str(sys.argv[2]) if len(sys.argv) > 2 else str(ROOT / "policies" / "v449.onnx")

P = {
    "ratio449": 0.60,
    "ceil449": 0.40,
    "wzMax449": 0.45,
    "vyMax449": 0.30,
    "rollMax449": 0.30,
    "pitchMax449": 0.60,
}


def gate(m):
    return next(a.g for n in m.graph.node if n.op_type == "If" for a in n.attribute if a.name == "else_branch")


m = onnx.load(src)
g = gate(m)
j = next(i for i, n in enumerate(g.node) if n.output[0] == "cand")
assert list(g.node[j].input) == ["beforeRear", "rearOk"], list(g.node[j].input)
g.node[j].input[0] = "beforeRearOrSoft449"
for k, v in P.items():
    g.initializer.append(N.from_array(np.float32(v), k))
ops = [
    ("Mul", "avg434 ratio449", "rel449"),
    ("Min", "rel449 ceil449", "cut449"),
    ("Less", "front cut449", "drop449"),
    ("And", "steadyMoving447 drop449", "softHit449"),
    ("Less", "wzabs wzMax449", "wz449ok"),
    ("Less", "vyabs vyMax449", "vy449ok"),
    ("And", "wz449ok vy449ok", "direct449"),
    ("Less", "rollabs rollMax449", "roll449ok"),
    ("Less", "pitchabs pitchMax449", "pitch449ok"),
    ("And", "roll449ok pitch449ok", "level449"),
    ("And", "direct449 level449", "softOK449"),
    ("And", "softHit449 ready", "softCand449a"),
    ("And", "softCand449a softOK449", "softCand449"),
    ("Or", "beforeRear softCand449", "beforeRearOrSoft449"),
]
for i, (op, ins, out) in enumerate(ops):
    g.node.insert(j + i, H.make_node(op, ins.split(), [out]))
onnx.checker.check_model(m, full_check=True)
onnx.save(m, dst)

# verify: removing the added nodes restores v448 byte-for-byte
t = onnx.load(dst)
b = gate(t)
del b.node[j:j + len(ops)]
b.node[j].input[0] = "beforeRear"
del b.initializer[-len(P):]
assert t.SerializeToString() == onnx.load(src).SerializeToString(), "unexpected graph edit"
print("wrote", dst, "nodes added", len(ops), "params", P)

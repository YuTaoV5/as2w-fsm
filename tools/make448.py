"""v448 = v447 + gate the ORIGINAL hit434 path with a 'was rolling' check (avg434 > minRoll448).

Root cause found by tracing: the original low-speed path `keep434 = (vx<=0.55) & blocked`
compares the current frame's front-wheel speed with the PREVIOUS frame.  When the robot
starts from standstill (all wheels 0), the very first ticks after vx ramps past 0.17
satisfy `blocked` because the previous frame was 0 -> a spurious stair entry fires at
t~0.16 s, holds stair mode for 45 ticks and then keeps `cool` busy for 16 more ticks.
If the real step is reached inside that cool window (e.g. green-pad start, 0.45 m
run-up at 0.4-0.5 m/s), the genuine step contact is ignored and the robot stalls at
the first riser.  Gate the original path with past-front-wheel speed > 0.04
(normalized, i.e. dq > 0.8 rad/s / 0.07 m/s) so a standstill start never triggers;
the new soft447 path already requires avg434 > 0.08 and is unchanged.
"""
import sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
import onnx
from onnx import helper as H
from onnx import numpy_helper as N
import numpy as np

src = str(sys.argv[1]) if len(sys.argv) > 1 else str(ROOT / "policies" / "v447.onnx")
dst = str(sys.argv[2]) if len(sys.argv) > 2 else str(ROOT / "policies" / "v448.onnx")
THR = 0.04


def gate(m):
    return next(a.g for n in m.graph.node if n.op_type == "If" for a in n.attribute if a.name == "else_branch")


m = onnx.load(src)
g = gate(m)
j = next(i for i, n in enumerate(g.node) if n.output[0] == "eitherBlock")
assert list(g.node[j].input) == ["frontHit447", "rearBlocked"], list(g.node[j].input)
g.node[j].input[0] = "frontHit448"
g.initializer.append(N.from_array(np.float32(THR), "minRoll448"))
ops = [
    ("Greater", "avg434 minRoll448", "roll448"),
    ("And", "hit434 roll448", "hit448"),
    ("Or", "hit448 softHit447", "frontHit448"),
]
for i, (op, ins, out) in enumerate(ops):
    g.node.insert(j + i, H.make_node(op, ins.split(), [out]))
onnx.checker.check_model(m, full_check=True)
onnx.save(m, dst)

# verify: removing the 3 nodes + init restores v447 byte-for-byte
t = onnx.load(dst)
b = gate(t)
del b.node[j:j + len(ops)]
b.node[j].input[0] = "frontHit447"
del b.initializer[-1]
assert t.SerializeToString() == onnx.load(src).SerializeToString(), "unexpected graph edit"
print("wrote", dst, "THR", THR, "nodes added", len(ops))

# also report v447 vs v446 structural patch (for the audit)
a = onnx.load(src)
ga = gate(a)
print("v447 added nodes before eitherBlock:", [(n.op_type, list(n.output), list(n.input)) for n in ga.node[j - 7:j]])

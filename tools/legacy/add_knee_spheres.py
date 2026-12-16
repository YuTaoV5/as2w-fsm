"""Add knee contact spheres to the calf bodies of flat/as2w_terrain.xml.

The calf mesh's lowest local point is about z = -0.1096 (body frame).  A 3 cm
sphere centred at z = -0.0840 puts its bottom 4 mm below the mesh, so the sphere
touches the ground first and the mesh no longer penetrates.  The spheres keep
the robot's collision filtering (contype=2 / conaffinity=1 -> ground only,
self-collision stays off).
"""
import pathlib
import re

p = pathlib.Path("/home/robot/as2w_fsm/flat/as2w_terrain.xml")
bak = pathlib.Path("/home/robot/as2w_fsm/flat/as2w_terrain.xml.bak-noknee")
if not bak.exists():
    bak.write_text(p.read_text(encoding="utf-8"), encoding="utf-8")

s = p.read_text(encoding="utf-8")
if "knee" in s:
    print("knee spheres already present")
else:
    for leg in ("FL", "FR", "RL", "RR"):
        body = f'<body name="{leg}_calf"'
        i = s.find(body)
        assert i >= 0, leg
        j = s.find(">", i) + 1
        geom = (f'\n      <geom name="{leg}_calf_knee" type="sphere" pos="0.003 0 -0.0840" '
                f'size="0.03" contype="2" conaffinity="1" rgba="0.95 0.55 0.2 0.35"/>')
        s = s[:j] + geom + s[j:]
    p.write_text(s, encoding="utf-8")
    print("added knee spheres to", p)

import mujoco
m = mujoco.MjModel.from_xml_path(str(p))
n = sum(1 for g in range(m.ngeom) if "knee" in mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "")
print("spheres:", sum(1 for g in range(m.ngeom) if int(m.geom_type[g]) == 2),
      "ngeom:", m.ngeom)

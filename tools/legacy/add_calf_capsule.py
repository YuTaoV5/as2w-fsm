"""Replace the calf mesh collision with an inflated capsule proxy.

Calf mesh in body frame spans z = -0.110 .. -0.024 with a cross-section radius of
about 0.045 m (from the compiled geom AABB).  A capsule of radius 0.049 centred
at z = -0.067 with half-length 0.040 covers the shin and protrudes 4 mm below the
mesh, so the mesh can no longer penetrate the ground.  The mesh keeps rendering
but loses collision (contype=0 / conaffinity=0); self-collision stays off.
"""
import pathlib
import re
import mujoco

p = pathlib.Path("/home/robot/as2w_fsm/flat/as2w_terrain.xml")
bak = pathlib.Path("/home/robot/as2w_fsm/flat/as2w_terrain.xml.bak-capsule")
if not bak.exists():
    bak.write_text(p.read_text(encoding="utf-8"), encoding="utf-8")

s = p.read_text(encoding="utf-8")
if "calf_proxy" in s:
    print("capsule proxies already present")
else:
    for leg in ("FL", "FR", "RL", "RR"):
        body = f'<body name="{leg}_calf"'
        i = s.find(body)
        assert i >= 0, leg
        j = s.find(">", i) + 1
        proxy = (f'\n      <geom name="{leg}_calf_proxy" type="capsule" pos="0.015 0 -0.067" '
                 f'euler="0 0 0" size="0.049 0.040" contype="2" conaffinity="1" '
                 f'rgba="0.95 0.55 0.2 0.25"/>')
        s = s[:j] + proxy + s[j:]
        # disable collision on the original calf mesh geom
        k = s.find(f'<body name="{leg}_calf"')
        seg_end = s.find("</body>", k)
        seg = s[k:seg_end]
        seg = re.sub(r'(<geom[^>]*?)(/?)>', lambda m: m.group(0), seg)  # no-op keep
        # find the mesh geom lines inside the calf body and zero their collision
        def zero(m):
            g = m.group(0)
            if "calf_proxy" in g:
                return g
            g = re.sub(r'contype="\d+"', 'contype="0"', g)
            g = re.sub(r'conaffinity="\d+"', 'conaffinity="0"', g)
            if 'contype=' not in g:
                g = g.replace("<geom", '<geom contype="0" conaffinity="0"', 1)
            return g
        seg = re.sub(r"<geom[^>]*/>", zero, seg)
        s = s[:k] + seg + s[seg_end:]
    p.write_text(s, encoding="utf-8")
    print("capsule proxies added, calf meshes collision-disabled")

m = mujoco.MjModel.from_xml_path(str(p))
cap = [g for g in range(m.ngeom) if int(m.geom_type[g]) == 3]   # mjGEOM_CAPSULE
print("capsules:", cap, "ngeom:", m.ngeom)

"""F160-native world for the new unified-model FSM (independent of the old FSM world).

Built from the F160 delivery `sim/robot.xml` + `sim/meshes/` with the *same* scene rules as
`harness_mj.scene_stairs_up`: floor & every box have friction 1.0 / solref 0.007 / contype 1 /
conaffinity 1 and all terrain geoms live in the **world body 0** (so the F160 harness
`contact_scan()` wheel-vs-world loads work unchanged); robot foot geoms get mu=1.0,
solref 0.007 and an extra STL-mesh collision geom (`{leg}_foot_mesh_col`), base/legs keep
mu=0.35 / solref 0.02 (robot.xml), physics option 5 ms implicitfast/elliptic/impratio10.

Lanes (explicit user-selected reset presets; the FSM never auto-detects/aligns/stops):
  native4  : F160 eval base 4 x 0.16 m, tread 0.30, width 1.6, first 1.3, platform 3.0, ramp 1.5   (default, y=0)
  native10 : F160 eval 10 x 0.16 m, tread 0.30, width 1.6, first 1.3, platform 3.0, ramp 2.0    (y=+4.0)
  lab      : old-style lab: 17/15/15/13 cm, tread 0.30, width 1.2, first 1.0, platform 0.4, ramp 3.0 (y=-3.0)
  long     : 9 x 0.15 m, tread 0.30, width 1.6, first -4.2, platform 0.8, ramp 2.0                (y=-6.0)
  flightB  : 6/12/18 cm, gap 0.15, platform 0.8, ramp 1.5, first -9.35, width 1.6                  (y=-10.4)
  flightC  : 8/16/24 cm, gap 0.15, platform 0.8, ramp 1.5, first -9.35, width 1.6                  (y=-8.2)
  wide     : 5 x 0.16 m, tread 0.70, width 2.0, first 2.5, platform 0.8, ramp 2.0                 (y=-12.6)
  flat     : flat start at (-6.0, 0) facing +x (7.3 m flat before native4)
"""
import math
import xml.etree.ElementTree as ET
from pathlib import Path

ENV_DIR = Path(__file__).resolve().parent
ROBOT_XML = ENV_DIR / "robot.xml"
WORLD_XML = ENV_DIR / "world_f160.xml"
MU = 1.0
LEGS = ("FL", "FR", "RL", "RR")

# name -> dict(x0, y, first, risers, tread, width, plen, ramp, gap)
LANES = {
    "native4":  dict(x0=0.3,   y=0.0,   first=1.3,  risers=[0.16] * 4,                  tread=0.30, width=1.6, plen=3.0, ramp=1.5, gap=0.0),
    "native10": dict(x0=0.3,   y=4.0,   first=1.3,  risers=[0.16] * 10,                 tread=0.30, width=1.6, plen=3.0, ramp=2.0, gap=0.0),
    "lab":      dict(x0=0.0,   y=-3.0,  first=1.0,  risers=[0.17, 0.15, 0.15, 0.13],     tread=0.30, width=1.2, plen=0.4, ramp=3.0, gap=0.0),
    "long":     dict(x0=-5.2,  y=-6.0,  first=-4.2, risers=[0.15] * 9,                  tread=0.30, width=1.6, plen=0.8, ramp=2.0, gap=0.0),
    "flightB":  dict(x0=-10.35, y=-10.4, first=-9.35, risers=[0.06, 0.12, 0.18],          tread=0.30, width=1.6, plen=0.8, ramp=1.5, gap=0.15),
    "flightC":  dict(x0=-10.35, y=-8.2, first=-9.35, risers=[0.08, 0.16, 0.24],          tread=0.30, width=1.6, plen=0.8, ramp=1.5, gap=0.15),
    "wide":     dict(x0=1.5,   y=-12.6, first=2.5,  risers=[0.16] * 5,                  tread=0.70, width=2.0, plen=0.8, ramp=2.0, gap=0.0),
    "flat":     dict(x0=-6.0,  y=0.0,   first=1.3,  risers=[0.16] * 4,                  tread=0.30, width=1.6, plen=3.0, ramp=1.5, gap=0.0),
}
LANE_KEYS = {"1": "native4", "2": "native10", "3": "lab", "4": "long", "5": "flightB", "6": "flightC", "7": "wide", "9": "flat"}


def lane_top(name):
    """Test/evaluation helper only: top height, x from which all 4 wheels are 'on top', platform x range."""
    g = LANES[name]
    top_h = float(sum(g["risers"]))
    x_last_riser = g["first"] + (len(g["risers"]) - 1) * g["tread"]
    x_end_steps = g["first"] + len(g["risers"]) * g["tread"]
    plat0 = x_end_steps + g["gap"]
    return dict(top_h=top_h, x_min=x_last_riser - 0.15, plat0=plat0, plat1=plat0 + g["plen"])


def _base_tree():
    tree = ET.parse(ROBOT_XML)
    root = tree.getroot()
    root.find("compiler").set("meshdir", ".")
    world = root.find("worldbody")
    for g in list(world.findall("geom")):
        world.remove(g)
    for l in list(world.findall("light")):
        world.remove(l)
    return tree, root, world


def _patch_robot(root, mu):
    fric = "%f 0.005 0.0001" % mu
    for leg in LEGS:
        foot = None
        for body in root.iter("body"):
            if body.get("name") == "%s_foot" % leg:
                foot = body
                break
        assert foot is not None, leg
        for g in list(foot.findall("geom")):
            g.set("friction", fric)
            g.set("solref", "0.007 1")
        ET.SubElement(foot, "geom", name="%s_foot_mesh_col" % leg, type="mesh", mesh="%s_foot" % leg,
                      friction=fric, contype="1", conaffinity="1", condim="3", solref="0.007 1",
                      rgba="0.62 0.62 0.66 1")


def _box(world, name, cx, cy, cz, sx, sy, sz, mu=MU, rgba="0.55 0.45 0.33 1", quat=None):
    attrs = dict(name=name, type="box", size="%.6f %.6f %.6f" % (sx / 2, sy / 2, sz / 2),
                 pos="%.6f %.6f %.6f" % (cx, cy, cz), friction="%f 0.005 0.0001" % mu, rgba=rgba,
                 contype="1", conaffinity="1", solref="0.007 1")
    if quat is not None:
        attrs["quat"] = " ".join("%.8f" % v for v in quat)
    ET.SubElement(world, "geom", **attrs)


def build_world(force=False, path=None):
    path = Path(path) if path else WORLD_XML
    if path.exists() and not force:
        return str(path)
    tree, root, world = _base_tree()
    ET.SubElement(world, "geom", name="floor", type="plane", size="0 0 0.05", pos="0 0 0",
                  friction="%f 0.005 0.0001" % MU, rgba="0.30 0.32 0.35 1", contype="1", conaffinity="1", solref="0.007 1")
    for lane, g in LANES.items():
        xk = g["first"]; hk = 0.0; y = g["y"]; w = g["width"]
        for k, dk in enumerate(g["risers"]):
            hk += dk
            _box(world, "%s_step%d" % (lane, k + 1), xk + g["tread"] / 2, y, hk / 2, g["tread"], w, hk)
            xk += g["tread"]
        top_h = hk
        x0 = xk + g["gap"]
        if g["plen"] > 0:
            _box(world, "%s_platform" % lane, x0 + g["plen"] / 2, y, top_h / 2, g["plen"], w, top_h,
                 rgba="0.50 0.42 0.30 1")
        if g["ramp"] > 0:
            L = math.hypot(g["ramp"], top_h)
            th = math.atan2(top_h, g["ramp"])
            t = 0.05
            cx = x0 + g["plen"] + g["ramp"] / 2 + math.sin(th) * t / 2
            cz = top_h / 2 - math.cos(th) * t / 2
            _box(world, "%s_ramp" % lane, cx, y, cz, L, w, t, rgba="0.42 0.36 0.28 1",
                 quat=[math.cos(th / 2), 0.0, math.sin(th / 2), 0.0])
    ET.SubElement(world, "light", pos="2 2 8", dir="-0.3 -0.3 -1", diffuse="0.7 0.7 0.7", specular="0.2 0.2 0.2")
    ET.SubElement(world, "light", pos="-5 -4 6", dir="0.6 0.5 -1", diffuse="0.35 0.35 0.4", specular="0.1 0.1 0.1")
    _patch_robot(root, MU)
    tree.write(path, encoding="unicode")
    return str(path)


if __name__ == "__main__":
    p = build_world(force=True)
    print("wrote", p)

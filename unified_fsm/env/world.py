"""F160-native world with the LEGACY FSM terrain (`flat/as2w_scene.xml`, copied to env/legacy/).

Terrain identical to the old FSM world: flat ground, sand/mud, water, gravel, 4 conical ramps,
5 obstacles, old stone steps (10/20/30 cm) with ramp, lab stairs (17/15/15/13 + platform + 3 m
ramp), flightB (6/12/18 + gap + platform + ramp), flightC (8/16/24 + gap + platform + ramp),
wide stairs (5 x 0.16, tread 0.70, width 2.0), long stairs (9 x 0.15, tread 0.30) -- all boxes,
friction, materials, lights and overview cameras unchanged from the old scene.

Only the ROBOT + PHYSICS are F160-native: robot body/actuators from `env/robot.xml`
(27.512 kg, 5 ms implicitfast/elliptic/impratio10, native affine PD, armature .01,
frictionloss .5/.15, cylinder+STL wheel, base/legs mu .35/solref .02) and the harness
`_patch_robot` additions (foot mu 1.0 / solref .007 + extra `{leg}_foot_mesh_col` mesh).

Terrain geoms in the old scene are static child bodies (lab_stairs, stair_flights, wide_stair,
long_stair, ...) and keep MuJoCo default contype=1/conaffinity=1 -> they collide with the F160
robot (base/legs contype1 conaff0, feet contype1 conaff1), exactly as the F160 eval scene.
Because they are NOT in body 0, the unified FSM overrides `sim.contact_scan()` to sum wheel
contacts against ALL non-robot bodies (world + static terrain); otherwise the F160 swing-load
classifier would miss every stair contact (the same bug found in the old FSM integration).

Lanes (explicit user reset presets; NOT auto alignment/detection):
  1 spawn   (0.0, 0.0)     yaw 0     -- old spawn, flat strip between sand/mud (default)
  3 flat    (4.8, -8.0)    yaw 0     -- old flip/open area, ~4 m flat ahead
  4 lab     (-0.3, -3.0)   yaw 0     -- old lab stairs (first riser x=1.0)
  5 wide    (1.5, -10.2)   yaw 0     -- wide stairs (first x=2.5)
  6 long    (-5.2, -5.2)   yaw 0     -- long stairs (first x=-4.2)
  7 flightB (-10.20, -2.0) yaw 0     -- flightB (F160 start -10.20 works with F160 plant; bumps at x=-10.0..-9.57)
  9 flightC (-10.35, -6.2) yaw 0     -- flightC (24 cm riser, OOD)
  g stones  (-4.2, 0.0)    yaw +90   -- old stone steps 10/20/30 cm facing +y
"""
import copy
import math
import xml.etree.ElementTree as ET
from pathlib import Path

ENV_DIR = Path(__file__).resolve().parent
ROBOT_XML = ENV_DIR / "robot.xml"
OLD_SCENE = ENV_DIR / "legacy" / "as2w_scene.xml"
WORLD_XML = ENV_DIR / "world_f160.xml"
LEGS = ("FL", "FR", "RL", "RR")
ROBOT_MESHES = {"base_link", "FL_hip", "FL_thigh", "FL_calf", "FL_foot", "FR_hip", "FR_thigh", "FR_calf", "FR_foot",
                "RL_hip", "RL_thigh", "RL_calf", "RL_foot", "RR_hip", "RR_thigh", "RR_calf", "RR_foot", "JT128"}

LANES = {
    "spawn":   dict(x0=0.0,    y0=0.0,   yaw=0.0),
    "flat":    dict(x0=4.8,    y0=-8.0,  yaw=0.0),
    "lab":     dict(x0=-0.3,   y0=-3.0,  yaw=0.0),
    "wide":    dict(x0=1.5,    y0=-10.2, yaw=0.0),
    "long":    dict(x0=-5.2,   y0=-5.2,  yaw=0.0),
    "flightB": dict(x0=-10.20, y0=-2.0,  yaw=0.0),
    "flightC": dict(x0=-10.35, y0=-6.2,  yaw=0.0),
    "stones":  dict(x0=-4.2,   y0=0.0,   yaw=90.0),
}
LANE_KEYS = {"1": "spawn", "3": "flat", "4": "lab", "5": "wide", "6": "long", "7": "flightB", "9": "flightC", "g": "stones"}

# stair-top geometry from the OLD scene (evaluation/tests only; never used by the state machine)
TOPS = {
    "lab":     dict(top_h=0.60, x_min=1.75, ramp_x=2.60, yc=-3.0,  half=0.60),
    "wide":    dict(top_h=0.80, x_min=5.15, ramp_x=6.80, yc=-10.2, half=1.00),
    "long":    dict(top_h=1.35, x_min=-1.95, ramp_x=-0.70, yc=-5.2, half=0.80),
    "flightB": dict(top_h=0.24, x_min=-8.90, ramp_x=-7.50, yc=-2.0,  half=0.80),
    "flightC": dict(top_h=0.32, x_min=-8.90, ramp_x=-7.50, yc=-6.2,  half=0.80),
    "stones":  dict(top_h=0.30, x_min=None, ramp_x=None, yc=3.0, half=0.50, y_min=2.60, y_max=3.60, xc=-4.2),
}


def lane_top(name):
    t = TOPS.get(name)
    return dict(t) if t else None


def _patch_robot_foot(root):
    """Same foot collision additions/friction as harness_mj._patch_robot (mu=1.0, solref 0.007)."""
    fric = "1.0 0.005 0.0001"
    for leg in LEGS:
        foot = None
        for b in root.iter("body"):
            if b.get("name") == "%s_foot" % leg:
                foot = b
                break
        assert foot is not None, leg
        for g in list(foot.findall("geom")):
            g.set("friction", fric)
            g.set("solref", "0.007 1")
        ET.SubElement(foot, "geom", name="%s_foot_mesh_col" % leg, type="mesh", mesh="%s_foot" % leg,
                      friction=fric, contype="1", conaffinity="1", condim="3", solref="0.007 1",
                      rgba="0.62 0.62 0.66 1")


def build_world(force=False, path=None):
    path = Path(path) if path else WORLD_XML
    if path.exists() and not force:
        return str(path)
    old = ET.parse(OLD_SCENE).getroot()
    rob = ET.parse(ROBOT_XML).getroot()
    out = ET.Element("mujoco", {"model": "AS2W_F160_legacyterrain"})
    comp = copy.deepcopy(rob.find("compiler"))
    comp.set("meshdir", ".")                            # env/ has meshes/*.STL (F160) ; F160 mesh file names already start with meshes/
    out.append(comp)
    out.append(copy.deepcopy(rob.find("option")))       # 5 ms implicitfast elliptic impratio10
    asset = ET.SubElement(out, "asset")
    for c in rob.find("asset"):
        asset.append(copy.deepcopy(c))
    for c in old.find("asset"):
        if c.tag == "mesh" and c.get("name") in ROBOT_MESHES:
            continue                                     # old robot meshes excluded; F160 meshes used above
        asset.append(copy.deepcopy(c))                   # textures/materials/inline terrain meshes
    vis = old.find("visual")
    if vis is not None:
        out.append(copy.deepcopy(vis))
    wb = ET.SubElement(out, "worldbody")
    rob_body = [c for c in rob.find("worldbody") if c.tag == "body"][0]
    wb.append(copy.deepcopy(rob_body))                   # F160 robot (base_link + legs + wheels)
    for c in old.find("worldbody"):
        if c.tag == "body" and c.get("name") == "base_link":
            continue                                     # old Y23 robot removed
        wb.append(copy.deepcopy(c))                      # all old terrain geoms/bodies/lights/cameras
    out.append(copy.deepcopy(rob.find("actuator")))      # F160 native actuators
    _patch_robot_foot(out)
    tree = ET.ElementTree(out)
    tree.write(path, encoding="unicode")
    return str(path)


if __name__ == "__main__":
    p = build_world(force=True)
    print("wrote", p)

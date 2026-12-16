"""Generate flat/as2w_scene_any.xml: our world map + the official mjlab AS2-W robot.

Used by the in-FSM AnyMotion player (same viewer / same world map; our robot and the
official AnyMotion robot live in one MuJoCo model, the official robot is parked far
away and teleported to a clear pad for each clip).

Sources:
  flat/as2w_scene.xml          — the unified world map + our Y23/v449 robot (first robot)
  assets/anymotion/scene.xml   — official AnyMotion as2w scene (robot subtree, actuators,
                                 contact excludes, mesh assets) — robot names are `robot/*`
The generated file is self-contained (mesh files under flat/meshes, already referenced by
flat/as2w_scene.xml); the official robot sits at (40, 0, 0.45) in qpos0 (parked off-camera).
"""
from pathlib import Path

P = Path(__file__).resolve().parents[1]
OUR = P / "flat" / "as2w_scene.xml"
ANY = P / "assets" / "anymotion" / "scene.xml"
OUT = P / "flat" / "as2w_scene_any.xml"
PARK = "40 0 0.45"

our = OUR.read_text(encoding="utf-8").splitlines()
anyx = ANY.read_text(encoding="utf-8").splitlines()

# ---- extract official robot pieces ----------------------------------------
robot_start = next(i for i, l in enumerate(anyx) if '<body name="robot/base_link"' in l)
depth = 0
robot_end = None
for i in range(robot_start, len(anyx)):
    depth += anyx[i].count("<body ") - anyx[i].count("</body>")
    if depth == 0:
        robot_end = i
        break
assert robot_end is not None
robot = anyx[robot_start:robot_end + 1]
robot = [l.replace('pos="0 0 0.45"', f'pos="{PARK}"', 1) if '<body name="robot/base_link"' in l else l for l in robot]

mesh_lines = [l for l in anyx if '<mesh name="robot/' in l]
assert len(mesh_lines) == 18, len(mesh_lines)
mesh_lines = [l.replace('file="', 'file="meshes/').replace('file="meshes/meshes/', 'file="meshes/') for l in mesh_lines]

act_start = next(i for i, l in enumerate(anyx) if l.strip() == "<actuator>")
act_end = next(i for i in range(act_start, len(anyx)) if anyx[i].strip() == "</actuator>")
act_lines = [l for l in anyx[act_start + 1:act_end] if l.strip()]
assert len(act_lines) == 16, len(act_lines)

excl = [l for l in anyx if "<exclude " in l]
print("robot body lines:", len(robot), "| meshes:", len(mesh_lines), "| actuators:", len(act_lines), "| excludes:", len(excl))

# ---- splice into our world XML --------------------------------------------
out = []
for l in our:
    if l.strip() == "</asset>":
        out.extend(mesh_lines)
        out.append(l)
    elif l.strip() == "</worldbody>":
        out.extend(["    <!-- official AnyMotion mjlab AS2-W robot (robot/*): parked at (40,0), teleported per clip -->"])
        out.extend(robot)
        out.append(l)
    elif "<actuator>" in l:
        # insert contact excludes before actuator, then the official actuators.
        # Our XML has <actuator>...motors...</actuator></mujoco> all on one line.
        assert "<contact>" not in "".join(our)
        out.extend(["  <contact>"] + excl + ["  </contact>"])
        assert "</actuator>" in l
        inner = l[l.index("<actuator>") + len("<actuator>"):l.index("</actuator>")]
        tail = l[l.index("</actuator>") + len("</actuator>"):]
        out.append("  <actuator>" + inner)
        out.extend(act_lines)
        out.append("  </actuator>" + tail)
    else:
        out.append(l)

OUT.write_text("\n".join(out) + "\n", encoding="utf-8", newline="\n")
print("wrote", OUT, OUT.stat().st_size, "bytes")

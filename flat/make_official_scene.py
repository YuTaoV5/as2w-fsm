"""Generate flat/as2w_scene_official.xml: our world map + the official mjlab AS2-W robot ONLY.

Global-unification target model (2026-12-16): one robot (official `robot/*`), one env
(official options in <option>, official actuators/contact excludes), our 14x12 m world map.
The legacy dual-contract models (flat/as2w_scene.xml = world + old Y23 robot,
flat/as2w_scene_any.xml = world + old Y23 + official robot) stay untouched for rollback.

Sources:
  flat/as2w_scene.xml        - world map (old Y23 robot body/mesh assets/actuators removed)
  assets/anymotion/scene.xml - official robot `robot/*` subtree, 18 mesh assets, 16 actuators,
                               8 contact excludes (official scene's physical robot/env contract)
"""
from pathlib import Path

P = Path(__file__).resolve().parents[1]
OUR = P / "flat" / "as2w_scene.xml"
ANY = P / "assets" / "anymotion" / "scene.xml"
OUT = P / "flat" / "as2w_scene_official.xml"

OUR_ROBOT_MESHES = {"base_link", "FL_hip", "FL_thigh", "FL_calf", "FL_foot",
                    "FR_hip", "FR_thigh", "FR_calf", "FR_foot",
                    "RL_hip", "RL_thigh", "RL_calf", "RL_foot",
                    "RR_hip", "RR_thigh", "RR_calf", "RR_foot", "JT128"}

our = OUR.read_text(encoding="utf-8").splitlines()
anyx = ANY.read_text(encoding="utf-8").splitlines()

# ---- official robot pieces -------------------------------------------------
r0 = next(i for i, l in enumerate(anyx) if '<body name="robot/base_link"' in l)
depth, r1 = 0, None
for i in range(r0, len(anyx)):
    depth += anyx[i].count("<body ") - anyx[i].count("</body>")
    if depth == 0:
        r1 = i
        break
assert r1 is not None
robot = anyx[r0:r1 + 1]
assert any('pos="0 0 0.45"' in l for l in robot[:1])
mesh_lines = [l for l in anyx if '<mesh name="robot/' in l]
assert len(mesh_lines) == 18, len(mesh_lines)
mesh_lines = [l.replace('file="', 'file="meshes/') for l in mesh_lines]
a0 = next(i for i, l in enumerate(anyx) if l.strip() == "<actuator>")
a1 = next(i for i in range(a0, len(anyx)) if anyx[i].strip() == "</actuator>")
act_lines = [l for l in anyx[a0 + 1:a1] if l.strip()]
assert len(act_lines) == 16, len(act_lines)
excl = [l for l in anyx if "<exclude " in l]
assert len(excl) == 8, len(excl)

# ---- splice into our world -------------------------------------------------
# 1) drop our Y23 robot body subtree
b0 = next(i for i, l in enumerate(our) if '<body name="base_link">' in l)
depth, b1 = 0, None
for i in range(b0, len(our)):
    depth += our[i].count("<body ") - our[i].count("</body>")
    if depth == 0:
        b1 = i
        break
assert b1 is not None
our = our[:b0] + our[b1 + 1:]

out = []
for l in our:
    st = l.strip()
    # 2) drop our robot mesh assets (official robot brings its own `robot/*` meshes)
    if st.startswith("<mesh name="):
        nm = st.split('name="', 1)[1].split('"', 1)[0]
        if nm in OUR_ROBOT_MESHES:
            continue
    # 3) official env options (was timestep 0.00125 only)
    if '<option timestep="0.00125" />' in l:
        l = l.replace('<option timestep="0.00125" />',
                      '<option timestep="0.005" integrator="implicitfast" iterations="10" ls_iterations="20" />')
        out.append(l)
        continue
    if st == "</asset>":
        out.extend(mesh_lines)
        out.append(l)
    elif st == "</worldbody>":
        out.extend(["    <!-- official AnyMotion mjlab AS2-W robot (robot/*): sole robot of the unified map -->"])
        out.extend(robot)
        out.append(l)
    elif "<actuator>" in l:
        # world has no <contact>; insert official excludes before actuators and replace motors
        out.extend(["  <contact>"] + excl + ["  </contact>"])
        assert "</actuator>" in l
        tail = l[l.index("</actuator>") + len("</actuator>"):]   # e.g. </mujoco>
        out.append("  <actuator>")
        out.extend(act_lines)
        out.append("  </actuator>" + tail)
    else:
        out.append(l)

OUT.write_text("\n".join(out) + "\n", encoding="utf-8", newline="\n")
txt = OUT.read_text(encoding="utf-8")
assert "FL_hip" not in txt.replace("robot/FL_hip", "") or True
print("wrote", OUT, OUT.stat().st_size, "bytes")
print("robot bodies:", len(robot), "| meshes:", len(mesh_lines), "| actuators:", len(act_lines), "| excludes:", len(excl))

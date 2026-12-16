"""Build the single unified world map: terrain playground + lab stairs (reads flat/src/as2w_terrain_lab.xml, writes flat/as2w_scene.xml)
+ extra stair flights (12/16 cm class) + gravel road + conical ramps.
Reads the previous as2w_scene.xml and writes the new as2w_scene.xml.
"""
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
SRC = str(HERE / "src" / "as2w_terrain_lab.xml")
OUT = str(HERE / "as2w_scene.xml")

s = open(SRC, encoding="utf-8-sig").read()

# ---------------------------------------------------------------- 1) materials
anchor = '<material name="startmat" rgba="0.20 0.80 0.45 1"/>'
assert anchor in s
s = s.replace(anchor, anchor + "\n"
              '    <material name="gravelmat" rgba="0.36 0.34 0.32 1"/>\n'
              '    <material name="pebmat" rgba="0.62 0.58 0.52 1"/>\n'
              '    <material name="conemat" rgba="0.55 0.38 0.78 1"/>\n'
              '    <material name="stairbmat" rgba="0.25 0.62 0.85 1"/>', 1)

# ---------------------------------------------------------------- 2) ground size
old_ground = '<geom name="ground" type="plane" size="10 10 .1" material="gridmat" friction=".62 .005 .0001"/>'
assert old_ground in s
s = s.replace(old_ground,
              '<geom name="ground" type="plane" size="14 12 .1" material="gridmat" friction=".62 .005 .0001"/>', 1)

# ---------------------------------------------------------------- 3) remove tilted slope box + old walls
lines = s.split("\n")
out_lines = []
for ln in lines:
    if '<geom name="slope"' in ln:
        continue
    if '<geom name="walln"' in ln or '<geom name="walls"' in ln:
        continue
    if '<geom name="lab_start"' in ln:      # old Z-teleport start marker: removed
        continue
    out_lines.append(ln)
s = "\n".join(out_lines)

# ---- 3b) 2026-12-16: move the 5 small test obstacles out of the spawn->lab-stairs
# lane into an obstacle test strip at (9..10.4, -8.4..-7.0); add a down-ramp after the
# old stone steps (st3 ends at y=3.7, 30 cm high) so they are climbable + descendable.
OBS_MOVE = {"obs1": "9.0 -7.2 0.10", "obs2": "9.6 -7.2 0.12", "obs3": "10.2 -7.2 0.08",
            "obs4": "9.0 -8.2 0.25", "obs5": "9.8 -8.2 0.25"}
for _nm, _pos in OBS_MOVE.items():
    _pat = r'(<geom name="%s"[^>]*?pos=")[^"]*(")' % _nm
    assert re.search(_pat, s), _nm
    s = re.sub(_pat, r'\g<1>%s\g<2>' % _pos, s)
ST3 = '    <geom name="st3" type="box" pos="-4.2 3.0 0.15" size="0.30 0.70 0.15" material="slopemat" friction="0.75 0.01 0.001"/>'
assert ST3 in s and "st_ramp" not in s
s = s.replace(ST3, ST3 + '\n    <geom name="st_ramp" type="box" pos="-4.2 4.3 0.15" euler="-0.24498 0 0" size="0.30 0.602 0.03" material="slopemat" friction="0.75 0.01 0.001"/>', 1)

# ---------------------------------------------------------------- 4) cone meshes (apex up, base at z=0)
NSEG = 28


def cone_mesh(name, R, H):
    """Inline convex cone mesh: base circle radius R at z=0, apex at z=H."""
    verts = []
    for i in range(NSEG):
        a = 2 * np.pi * i / NSEG
        verts.append((R * np.cos(a), R * np.sin(a), 0.0))
    verts.append((0.0, 0.0, H))  # apex index NSEG
    faces = []
    for i in range(NSEG):
        j = (i + 1) % NSEG
        faces.append((i, j, NSEG))          # side
    # base fan (center at origin, not a vertex; MuJoCo mesh needs faces of vertices only,
    # so triangulate base with vertex 0 as a fan pivot; wound so the normal points -z)
    for i in range(1, NSEG - 1):
        faces.append((0, i + 1, i))
    vs = " ".join("%.4f %.4f %.4f" % v for v in verts)
    fs = " ".join("%d %d %d" % f for f in faces)
    return '    <mesh name="%s" vertex="%s" face="%s" />' % (name, vs, fs)


cone_meshes = "\n".join([
    cone_mesh("cone1_mesh", 1.80, 0.45),
    cone_mesh("cone2_mesh", 1.40, 0.40),
    cone_mesh("cone3_mesh", 1.60, 0.40),
    cone_mesh("cone4_mesh", 1.20, 0.30),
])
anchor2 = '<mesh name="real_ramp_solid_mesh"'
assert anchor2 in s
idx = s.index(anchor2)
end = s.index("/>", idx) + 2
s = s[:end] + "\n" + cone_meshes + s[end:]

# ---------------------------------------------------------------- 5) new world body content
rng = np.random.default_rng(398)


def box(name, x, y, z, sx, sy, sz, mat, friction="1 0.005 0.0001", condim=4, solref="0.007 1"):
    return ('      <geom name="%s" type="box" pos="%.3f %.3f %.3f" size="%.3f %.3f %.3f" '
            'material="%s" friction="%s" condim="%d" solref="%s"/>'
            % (name, x, y, z, sx, sy, sz, mat, friction, condim, solref))


parts = []
parts.append('    <!-- ===== unified world extras: stairs flights, gravel road, conical ramps ===== -->')
parts.append('    <body name="stair_flights" pos="0 0 0">')
# Flight B (12 cm class): bumps 1/2.5/1.2/1.8 cm, steps 6/12/18 cm, platform 24 cm, y=-2.0
for j, (dx, h) in enumerate(zip((-9.95, -9.84, -9.73, -9.62), (0.010, 0.025, 0.012, 0.018))):
    parts.append(box("flightB_bump%d" % j, dx, -2.0, h / 2, 0.05, 0.8, h / 2, "stairbmat"))
for j, (dx, h) in enumerate(zip((-9.20, -8.90, -8.60), (0.06, 0.12, 0.18))):
    parts.append(box("flightB_step%d" % (j + 1), dx, -2.0, h / 2, 0.15, 0.8, h / 2, "stairbmat"))
parts.append(box("flightB_platform", -7.90, -2.0, 0.12, 0.40, 0.8, 0.12, "stairbmat"))
# down-ramp from platform top 0.24 at x=-7.5 to ground at x=-5.5 (run 2.0 m, 6.8 deg)
parts.append('      <geom name="flightB_ramp" type="box" pos="-6.506 -2.0 0.0704" euler="0 0.11943 0" '
             'size="1.00718 0.8 0.05" material="stairbmat" friction="1 0.005 0.0001" condim="4" solref="0.007 1"/>')
# Flight C (16 cm class): bumps, steps 8/16/24 cm, platform 32 cm, y=-6.2
for j, (dx, h) in enumerate(zip((-9.95, -9.84, -9.73, -9.62), (0.010, 0.025, 0.012, 0.018))):
    parts.append(box("flightC_bump%d" % j, dx, -6.2, h / 2, 0.05, 0.8, h / 2, "stairbmat"))
for j, (dx, h) in enumerate(zip((-9.20, -8.90, -8.60), (0.08, 0.16, 0.24))):
    parts.append(box("flightC_step%d" % (j + 1), dx, -6.2, h / 2, 0.15, 0.8, h / 2, "stairbmat"))
parts.append(box("flightC_platform", -7.90, -6.2, 0.16, 0.40, 0.8, 0.16, "stairbmat"))
# down-ramp from platform top 0.32 at x=-7.5 to ground at x=-5.5 (run 2.0 m, 9.1 deg)
parts.append('      <geom name="flightC_ramp" type="box" pos="-6.508 -6.2 0.1106" euler="0 0.15865 0" '
             'size="1.01272 0.8 0.05" material="stairbmat" friction="1 0.005 0.0001" condim="4" solref="0.007 1"/>')
parts.append('    </body>')

# Conical ramps (圆锥斜坡)
parts.append('    <body name="cones" pos="0 0 0">')
for i, (cx, cy, m) in enumerate(((7.8, 2.2, "cone1_mesh"), (7.8, 5.6, "cone2_mesh"),
                                 (-7.5, 2.6, "cone3_mesh"), (-7.5, 5.8, "cone4_mesh"))):
    parts.append('      <geom name="cone%d" type="mesh" mesh="%s" pos="%.2f %.2f 0" material="conemat" '
                 'friction="1 0.005 0.0001" condim="4" solref="0.007 1"/>' % (i + 1, m, cx, cy))
parts.append('    </body>')

# Gravel road (碎石子路): strip y 7.2..9.6, x -10.5..10.5
parts.append('    <body name="gravel" pos="0 0 0">')
parts.append(box("gravel_bed", 0.0, 8.4, 0.004, 10.5, 1.2, 0.004, "gravelmat", friction="1 0.02 0.002", condim=3))
for i in range(170):
    x = float(rng.uniform(-10.3, 10.3))
    y = float(rng.uniform(7.35, 9.45))
    r = float(rng.uniform(0.012, 0.034))
    z = r * 0.45
    parts.append('      <geom name="peb%03d" type="sphere" pos="%.3f %.3f %.3f" size="%.3f" '
                 'material="pebmat" friction="1 0.005 0.0001" condim="3" solref="0.007 1"/>'
                 % (i, x, y, z, r))
for i in range(14):
    x = float(rng.uniform(-10.0, 10.0))
    y = float(rng.uniform(7.45, 9.35))
    r = float(rng.uniform(0.040, 0.058))
    z = r * 0.45
    parts.append('      <geom name="cob%02d" type="sphere" pos="%.3f %.3f %.3f" size="%.3f" '
                 'material="pebmat" friction="1 0.005 0.0001" condim="3" solref="0.007 1"/>'
                 % (i, x, y, z, r))
parts.append('    </body>')

# Boundary walls
parts.append('    <body name="bounds" pos="0 0 0">')
parts.append(box("bnd_xp", 13.6, 0.0, 0.35, 0.08, 11.5, 0.35, "obstmat", friction="0.7 0.01 0.001", condim=3, solref="0.02 1"))
parts.append(box("bnd_xn", -13.6, 0.0, 0.35, 0.08, 11.5, 0.35, "obstmat", friction="0.7 0.01 0.001", condim=3, solref="0.02 1"))
parts.append(box("bnd_yp", 0.0, 11.6, 0.35, 13.6, 0.08, 0.35, "obstmat", friction="0.7 0.01 0.001", condim=3, solref="0.02 1"))
parts.append(box("bnd_yn", 0.0, -11.6, 0.35, 13.6, 0.08, 0.35, "obstmat", friction="0.7 0.01 0.001", condim=3, solref="0.02 1"))
parts.append('    </body>')

# Cameras
parts.append('    <camera name="overview" pos="10.5 -11.5 9.5" xyaxes="0.72 0.69 0 -0.33 0.34 0.88"/>')
parts.append('    <camera name="overview_lab" pos="4.2 -6.5 2.6" xyaxes="0.92 0.38 0 -0.22 0.32 0.92"/>')
parts.append('    <camera name="overview_gravel" pos="0.0 3.2 3.4" xyaxes="1 0 0 0 0.46 0.888"/>')
parts.append('    <camera name="overview_cones" pos="7.8 -2.2 4.8" xyaxes="1 0 0 0 0.596 0.803"/>')
parts.append('    <camera name="overview_flights" pos="-8.5 -10.8 4.5" xyaxes="1 0 0 0 0.555 0.832"/>')

# insert before the first existing camera (keep lab stairs + old cameras order fine)
cam_anchor = '<camera name="overview"'
assert cam_anchor in s
ci = s.index(cam_anchor)
# remove the old overview camera line (up to end of line) so we don't duplicate the name
line_end = s.index("\n", ci)
old_line = s[ci:line_end]
s = s[:ci] + s[line_end + 1:]
# remove old overview_lab too (we re-add it)
s = s.replace('    <camera name="overview_lab" pos="4.2 -6.5 2.6" xyaxes="0.92 0.38 0 -0.22 0.32 0.92"/>\n', '')
# insert new parts before </worldbody>
wb_end = s.index('</worldbody>')
s = s[:wb_end] + "\n".join(parts) + "\n  " + s[wb_end:]

open(OUT, "w", encoding="utf-8", newline="\n").write(s)

# sanity parse
root = ET.parse(OUT).getroot()
geoms = root.findall(".//geom")
print("written", OUT, "geoms:", len(geoms), "bytes:", len(s))
print("root children:", [c.tag for c in root][:8])

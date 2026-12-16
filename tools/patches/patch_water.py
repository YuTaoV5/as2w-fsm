"""Add a water pool zone to gen_terrain.py and regenerate the scene."""
import pathlib

p = pathlib.Path("/home/robot/as2w_fsm/gen_terrain.py")
s = p.read_text(encoding="utf-8")

water_tex = (
    '    <texture type="2d" name="watertex" builtin="flat" rgb1="0.20 0.48 0.75" width="64" height="64"/>\n'
    '    <material name="watermat" texture="watertex" rgba="0.20 0.48 0.75 0.45"/>\n'
)
anchor = '    <texture type="2d" name="slopetex"'
if water_tex not in s:
    s = s.replace(anchor, water_tex + anchor, 1)

water_geoms = (
    "\n"
    "    <!-- water / shallow pool: soft slippery bed + translucent sheet -->\n"
    '    <geom name="waterbed" type="box" pos="0 4.4 0.01" size="1.4 1.0 0.02" '
    'material="watermat" friction="0.12 0.01 0.001" solref="0.02 1" '
    'solimp="0.9 0.99 0.002"/>\n'
    '    <geom name="watersurf" type="box" pos="0 4.4 0.06" size="1.4 1.0 0.002" '
    'material="watermat" contype="0" conaffinity="0"/>\n'
)
wall_anchor = "    <!-- low wall to keep the runtime bounded -->"
if "waterbed" not in s:
    s = s.replace(wall_anchor, water_geoms + wall_anchor, 1)

p.write_text(s, encoding="utf-8")
print("patched gen_terrain.py")

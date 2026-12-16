"""Darken the ground into a mirror-like checkerboard and dim the headlight."""
import pathlib

p = pathlib.Path("/home/robot/as2w_fsm/gen_terrain.py")
s = p.read_text(encoding="utf-8")

# 1) darker checker texture + strong reflection
s = s.replace(
    '<texture type="2d" name="grid" builtin="checker" rgb1="0.86 0.87 0.89" rgb2="0.62 0.64 0.68" width="300" height="300"/>',
    '<texture type="2d" name="grid" builtin="checker" rgb1="0.20 0.22 0.25" rgb2="0.09 0.10 0.12" width="300" height="300"/>')
s = s.replace(
    '<material name="gridmat" texture="grid" texrepeat="20 20" reflectance="0.12"/>',
    '<material name="gridmat" texture="grid" texrepeat="20 20" reflectance="0.65" '
    'specular="0.9" shininess="0.9"/>')

# 2) dim the headlight so the scene is darker
s = s.replace(
    '<headlight ambient="0.38 0.40 0.45" diffuse="0.55 0.55 0.55" specular="0.12 0.12 0.12"/>',
    '<headlight ambient="0.10 0.11 0.13" diffuse="0.30 0.30 0.32" specular="0.05 0.05 0.05"/>')

# 3) tone down the terrain colours a bit
for a, b in (
    ('rgb1="0.86 0.75 0.47"', 'rgb1="0.62 0.54 0.33"'),
    ('RGBKEEP', 'RGBKEEP'),
):
    s = s.replace(a, b)
s = s.replace('<light directional="true" pos="0 0 8" dir="-0.35 -0.25 -1" diffuse="0.85 0.85 0.80"/>',
              '<light directional="true" pos="0 0 8" dir="-0.35 -0.25 -1" diffuse="0.55 0.55 0.52"/>')
s = s.replace('<light pos="2 2 4" dir="-0.5 -0.5 -1" diffuse="0.35 0.37 0.45"/>',
              '<light pos="2 2 4" dir="-0.5 -0.5 -1" diffuse="0.22 0.24 0.30"/>')

p.write_text(s, encoding="utf-8")
print("patched: dark mirror ground")

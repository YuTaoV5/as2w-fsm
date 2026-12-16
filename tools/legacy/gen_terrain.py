
import io, re
src = open('flat/as2w_flat.xml', encoding='utf-8').read().replace('\r\n', '\n')

assets = '''
    <texture type="skybox" builtin="gradient" rgb1="0.42 0.55 0.72" rgb2="0.06 0.08 0.14" width="512" height="3072"/>
    <texture type="2d" name="grid" builtin="checker" rgb1="0.20 0.22 0.25" rgb2="0.09 0.10 0.12" width="300" height="300"/>
    <material name="gridmat" texture="grid" texrepeat="20 20" reflectance="0.65" specular="0.9" shininess="0.9"/>
    <texture type="2d" name="sandtex" builtin="flat" rgb1="0.62 0.54 0.33" width="64" height="64"/>
    <material name="sandmat" texture="sandtex" rgba="0.86 0.75 0.47 1"/>
    <texture type="2d" name="mudtex" builtin="flat" rgb1="0.30 0.24 0.16" width="64" height="64"/>
    <material name="mudmat" texture="mudtex" rgba="0.30 0.24 0.16 1"/>
    <texture type="2d" name="obstex" builtin="flat" rgb1="0.72 0.28 0.24" width="64" height="64"/>
    <material name="obstmat" texture="obstex" rgba="0.72 0.28 0.24 1"/>
    <texture type="2d" name="watertex" builtin="flat" rgb1="0.20 0.48 0.75" width="64" height="64"/>
    <material name="watermat" texture="watertex" rgba="0.20 0.48 0.75 0.45"/>
    <texture type="2d" name="slopetex" builtin="flat" rgb1="0.45 0.52 0.60" width="64" height="64"/>
    <material name="slopemat" texture="slopetex" rgba="0.45 0.52 0.60 1"/>
'''

visual = '''  <visual>
    <headlight ambient="0.10 0.11 0.13" diffuse="0.30 0.30 0.32" specular="0.05 0.05 0.05"/>
    <global offwidth="1600" offheight="900"/>
    <map znear="0.02" zfar="80"/>
    <quality shadowsize="4096"/>
  </visual>
'''

terrain = '''
    <light directional="true" pos="0 0 8" dir="-0.35 -0.25 -1" diffuse="0.55 0.55 0.52"/>
    <light pos="2 2 4" dir="-0.5 -0.5 -1" diffuse="0.22 0.24 0.30"/>
    <geom name="ground" type="plane" size="10 10 .1" material="gridmat" friction=".62 .005 .0001"/>

    <!-- sand zone (high friction, soft) -->
    <geom name="sand" type="box" pos="2.6 0 0.02" size="1.2 1.2 0.02" material="sandmat" friction="1.1 0.03 0.002"/>
    <!-- mud zone (low friction) -->
    <geom name="mud" type="box" pos="-2.6 0 0.02" size="1.2 1.2 0.02" material="mudmat" friction="0.42 0.02 0.001"/>

    <!-- obstacle corridor -->
    <geom name="obs1" type="box" pos="0.0 1.6 0.10" size="0.06 0.30 0.10" material="obstmat" friction="0.7 0.01 0.001"/>
    <geom name="obs2" type="box" pos="0.6 -1.6 0.12" size="0.06 0.30 0.12" material="obstmat" friction="0.7 0.01 0.001"/>
    <geom name="obs3" type="box" pos="-0.7 1.9 0.08" size="0.20 0.06 0.08" material="obstmat" friction="0.7 0.01 0.001"/>
    <geom name="obs4" type="cylinder" pos="1.2 1.2 0.25" size="0.03 0.25" material="obstmat" friction="0.7 0.01 0.001"/>
    <geom name="obs5" type="cylinder" pos="1.2 -1.2 0.25" size="0.03 0.25" material="obstmat" friction="0.7 0.01 0.001"/>

    <!-- slope -->
    <geom name="slope" type="box" pos="4.2 0 0.30" size="0.9 1.0 0.04" euler="0 -0.22 0" material="slopemat" friction="0.75 0.01 0.001"/>
    <!-- stairs -->
    <geom name="st1" type="box" pos="-4.2 1.2 0.05" size="0.30 0.50 0.05" material="slopemat" friction="0.75 0.01 0.001"/>
    <geom name="st2" type="box" pos="-4.2 2.0 0.10" size="0.30 0.30 0.10" material="slopemat" friction="0.75 0.01 0.001"/>
    <geom name="st3" type="box" pos="-4.2 3.0 0.15" size="0.30 0.70 0.15" material="slopemat" friction="0.75 0.01 0.001"/>

    <!-- water / shallow pool: soft slippery bed + translucent sheet -->
    <geom name="waterbed" type="box" pos="0 4.4 0.01" size="1.4 1.0 0.02" material="watermat" friction="0.12 0.01 0.001" solref="0.02 1" solimp="0.9 0.99 0.002"/>
    <geom name="watersurf" type="box" pos="0 4.4 0.06" size="1.4 1.0 0.002" material="watermat" contype="0" conaffinity="0"/>
    <!-- low wall to keep the runtime bounded -->
    <geom name="walln" type="box" pos="0 6 0.30" size="8 0.08 0.30" material="obstmat" friction="0.7 0.01 0.001"/>
    <geom name="walls" type="box" pos="0 -6 0.30" size="8 0.08 0.30" material="obstmat" friction="0.7 0.01 0.001"/>

    <camera name="overview" pos="5.5 -5.5 3.6" xyaxes="0.7 0.7 0 -0.25 0.25 0.93"/>
'''

# inject assets + visual
src = src.replace('  </asset>', assets + '  </asset>')
src = src.replace('  <worldbody>', visual + '  <worldbody>')
# replace the plain ground with the terrain course
old = '  <geom name="ground" type="plane" size="4 4 .1" friction=".62 .005 .0001" quat="1.0 0 0.0 0" /></worldbody>'
assert old in src, 'ground line not found'
src = src.replace(old, terrain + '  </worldbody>')
open('flat/as2w_terrain.xml', 'w', encoding='utf-8').write(src)
print('written flat/as2w_terrain.xml', len(src))

import numpy as np
import as2w_fsm as A
import collect_sideflip_fail as C
import audit_sideflip_hold_variants as V
print("before", A.SideFlip)
A.SideFlip = V.Hold70
print("after", A.SideFlip)
a = type("Args", (), {})()
a.root="."; a.no_auto_glide=False; a.trick="sit"; a.model="flat/as2w_terrain.xml"
sim, skills = A.build(a)
print("skill type", type(skills["SIDEFLIP"]))

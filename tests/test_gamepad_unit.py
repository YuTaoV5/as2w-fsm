import importlib.util, sys, types
import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
sys.modules["mujoco"] = types.ModuleType("mujoco")
p = _os.path.join(_os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))), "as2w_fsm.py")
spec = importlib.util.spec_from_file_location("as2w_fsm", p); A = importlib.util.module_from_spec(spec); spec.loader.exec_module(A)
gp = A.Gamepad(verbose=False)
# centered
gp.axes = {0:128,1:127,2:0,3:128,4:127,5:0,16:0,17:0}
assert gp.command() is None, gp.command()
# full forward
gp.axes[1] = 0
c = gp.command(); print("fwd:", c); assert abs(c[0]-1.20)<1e-6 and abs(c[1])<1e-6 and abs(c[2])<1e-6
# half forward (raw 63 -> (127-63)/127=0.504 -> deadzone rescaled)
gp.axes[1] = 63
c = gp.command(); print("half:", c); assert 0.50 < c[0] < 0.55
# stick right -> strafe right (vy negative)
gp.axes[1]=127; gp.axes[0]=255
c = gp.command(); print("right:", c); assert abs(c[1]+0.40)<1e-6
# right stick right -> wz negative
gp.axes[0]=128; gp.axes[3]=255
c = gp.command(); print("turn right:", c); assert abs(c[2]+0.80)<1e-6
# R2 (axis 5) is unused in the capability envelope -> no change
gp.axes[3]=128; gp.axes[5]=255; gp.axes[1]=0
c = gp.command(); print("R2 unused:", c); assert abs(c[0]-1.20)<1e-6
# fine L2 (axis 2)
gp.axes[5]=0; gp.axes[2]=255; c = gp.command(); print("fine:", c); assert abs(c[0]-0.48)<1e-6
# deadzone: small deflection -> None
gp.axes[2]=0; gp.axes[1]=120; c=gp.command(); print("deadzone:", c); assert c is None
# dpad actions
gp.axes[16]=0; gp.axes[17]=-1; gp._hat_event(); assert gp.take_actions()==["jump"]
gp.axes[17]=0; gp._hat_event(); gp.axes[16]=1; gp._hat_event()
assert gp.take_actions()==["shake"]
# button emit
gp._emit("cross", "stop"); gp._emit("l3", "trick_cycle")
print("actions:", gp.take_actions())
# _probe on non-linux/absent path
print("probe missing:", gp._probe("/dev/input/event99"))
print("ALL GAMEPAD LOGIC TESTS PASSED")

# --unified-pad guest layer (new FSM legacy wrapper): base D-pad & L1/R1 disabled; R2=AnyMotion layer
gu = A.Gamepad(verbose=False, unified_pad=True)
gu.axes = {0:128,1:127,2:0,3:128,4:127,5:0,16:0,17:0}
gu._hat_event(); gu.axes[17]=-1; gu._hat_event()
assert gu.take_actions()==[], gu.take_actions()
gu.axes[17]=0; gu._hat_event(); gu._emit("l1", gu.btn_action.get("l1")); gu._emit("r1", gu.btn_action.get("r1"))
assert gu.take_actions()==[]
gu.r2=True; gu.axes[5]=255; gu.axes[16]=0; gu.axes[17]=-1; gu._hat_event(); got=gu.take_actions()
print("unified R2+dpad:", got); assert got and got[0]=="am_family_prev"
gu.axes[17]=0; gu._hat_event(); gu.axes[16]=1; gu._hat_event(); got=gu.take_actions()
print("unified R2+dpad right:", got); assert got and got[0]=="am_next"
gu._emit("l1", "sideflip"); assert gu.take_actions()==["AM/103"]
gu._emit("r3", "f160walk"); assert gu.take_actions()==["am_play"]
gu.r2=False; gu.axes[5]=0
gu._emit("r3", "f160walk"); assert gu.take_actions()==["f160walk"]
gu._emit("l1", gu.btn_action.get("l1")); assert gu.take_actions()==[]
# default (standalone old FSM) still maps L1 to sideflip and D-pad to jump
gd = A.Gamepad(verbose=False)
gd._emit("l1", gd.btn_action.get("l1")); assert gd.take_actions()==["sideflip"]
print("UNIFIED PAD GUEST LOGIC PASSED")

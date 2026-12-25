"""SIM_ONLY. Test the policy boundary independently of terrain and telemetry."""
from pathlib import Path
import sys, numpy as np, mujoco
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import unified_fsm as U

def forbidden(*args,**kwargs):
    raise AssertionError("world state read in control")

def test_direct():
    f=U.UnifiedFSM(lane="flat")
    # Suppress UI, then make any control read of world pose, contacts or linear velocity fail.
    f.telemetry=lambda: {}
    f.sim.contact_scan=f.sim.yaw=f.sim.root_xyz=f.sim.vel_body=f._yaw=forbidden
    models=["w3l_2000","w3l_3500","soup75","c2_50","ctrl_200","f160","v449","v454","v454_old"]
    checks=zero=frames=0
    for model in models:
        for yaw in (-179,-120,-60,0,90,179):
            f.reset_lane("flat",yaw_deg=yaw,quiet=True)
            assert f._enter_walk(model)
            hist=None
            last=np.zeros(16)
            for stick in [(0,0,.8)]*50+[(.6,0,0)]*30+[(0,0,-.02)]*5+[(0,0,0)]*35:
                x,y,z=stick
                w3=model.startswith("w3")
                cmd=np.array([x*(.7/1.2 if w3 else 1),y,z*(.9/.8 if w3 else 1)])
                if w3:
                    pilot=f.w3_2000 if model=="w3l_2000" else f.w3_3500
                    gyro,grav,err,dq=f.sim.parts()
                    frame=np.r_[gyro*.25,grav,cmd*[2,2,.25],err,dq*.05,last]
                    hist=np.tile(frame,(6,1)) if hist is None else np.vstack([frame,hist[:5]])
                    obs=hist.reshape(1,342).astype(np.float32)
                    last=np.clip(pilot.sess.run(None,{pilot.inp:obs})[0][0].astype(float),-100,100)
                    target=np.r_[f.sim.default[:12]+.25*last[:12],10*last[12:]]
                f.step(stick)
                assert f.state in ("F160WALK","FLATWALK")
                if model!="f160":
                    np.testing.assert_allclose(f.last_cmd,cmd,rtol=0,atol=1e-12)
                else:
                    assert f.last_cmd[2]==0
                if not any(stick):
                    assert not any(f.last_cmd)
                    zero+=1
                if w3:
                    np.testing.assert_array_equal(pilot.obs.hist.astype(np.float32),obs.reshape(6,57))
                    np.testing.assert_array_equal(pilot.last_a,last)
                    np.testing.assert_array_equal([f.sim.data.ctrl[f.sim.aid[n]] for n in U.H.ACTION_ORDER],target)
                    checks+=1
                frames+=1
    print("PROPRIO_PASS",mujoco.__version__,len(models),frames,zero,checks)

if __name__=="__main__":
    test_direct()

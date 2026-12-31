"""In-memory only. Never initializes a DDS participant."""
import json,struct
import numpy as np
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_ as state
from handover import Session,Interlock,check_assets,CRC
from policy import SLOTS
from hg_command import to_cdr
from net import ROOT,load

def message(d,tick,crc):
    msg=state()
    msg.tick=tick
    msg.mode_machine=2
    for i,s in enumerate(SLOTS):
        m=msg.motor_state[int(s)]
        m.q=float(d[i]);m.dq=float(d[16+i]);m.mode=1
    msg.imu_state.quaternion=d[32:36].tolist()
    msg.imu_state.gyroscope=d[36:39].tolist()
    vx,vy,wz,ry,lt=d[40:]
    msg.wireless_remote=list(struct.pack('<2sH5f16x',b'\x55\x51',int(d[39]),-vy,-wz,ry,lt,vx))
    msg.crc=crc.Crc(msg)
    return msg

def check(ok,why):
    if not ok:raise RuntimeError(why)

def replay(nets,name,n):
    a=np.load(ROOT/('frames_'+name+'.npz'),allow_pickle=False)
    f=Session(nets)
    check(a['frames'].shape==(n,45) and a['plans'].shape==(n,48) and a['states'].shape==(n,),name)
    worst=0.
    count=0
    # Frozen r06 targets stay intact. Only the documented, settled post-DR199
    # leg gains differ in FSM02. Derive that delta from fixed fixture indices.
    ramp_start={'flip':477,'chain':1711}.get(name,n)
    ramp_count=0
    for i,(d,expected,stage) in enumerate(zip(a['frames'],a['plans'],a['states'])):
        msg=message(d,i*20,f.crc)
        out=f.ingest(msg,i*.02,i*.02)
        check(f.fsm.state==stage,(name,i,stage,f.fsm.state,f.fsm.fault))
        if out is None:
            check(stage=='WAIT' and not expected.any(),'missing')
            continue
        wire=out.serialize()
        check(wire==to_cdr(out),'HG CDR mismatch')
        pkt=type(out).deserialize(wire)
        check(f.crc.Crc(pkt)==pkt.crc and pkt.mode_pr==0 and pkt.mode_machine==2,'CRC')
        check(all(m.mode==(k<16) and not m.tau for k,m in enumerate(pkt.motor_cmd)),'mode')
        m=[pkt.motor_cmd[int(s)] for s in SLOTS]
        if i>=ramp_start:
            check(stage=='STAND' and np.all(expected[16:28]==55.) and
                  np.all(expected[32:44]==2.),'post-flip source')
            u=min(1.,(i-ramp_start+1)/20.)
            a=3*u**2-2*u**3
            expected=expected.copy()
            expected[16:28]=55.+145.*a
            expected[32:44]=2.+2.*a
            ramp_count+=1
        diff=np.r_[[v.q for v in m[:12]],[v.dq for v in m[12:]],[v.kp for v in m],[v.kd for v in m]]-expected
        check(all(v.dq==0 for v in m[:12]),'leg velocity')
        if stage=='FLAT' and f.fsm.actor.hold is not None:
            check(all(v.kp==20. for v in m[12:]),'hold gain')
            diff[28:32]-=20
            check(max(abs((np.array([v.q for v in m[12:]])-f.fsm.actor.hold+np.pi)%(2*np.pi)-np.pi))<5e-5,'hold angle')
        else:check(all(v.q==0 for v in m[12:]),'free wheel q')
        check(np.isfinite(diff).all() and max(abs(diff))<5e-5,(name,i,stage,max(abs(diff))))
        worst=max(worst,float(max(abs(diff))))
        count+=1
    check(f.fsm.state=='STAND','end')
    return dict(case=name,frames=n,encoded=count,max_error=worst,
                new_post_flip_gain_frames=ramp_count)

def faults():
    crc=CRC()
    d=np.load(ROOT/'frames_chain.npz')['frames'][0]
    for kind in ('duplicate','old','crc','stale','gap','mode','motor','X','header'):
        lock=Interlock()
        lock.observe(message(d,10,crc),0.,0.,crc)
        msg=message(d,{'duplicate':10,'old':9}.get(kind,11),crc)
        if kind=='mode':msg.mode_machine=1
        if kind=='motor':msg.motor_state[0].motorstate=1
        if kind=='X':msg.wireless_remote[3]=4
        if kind=='header':msg.wireless_remote[0]=0
        msg.crc=crc.Crc(msg)^int(kind=='crc')
        t=.03 if kind=='gap' else .001
        try:lock.observe(msg,t,t+(.03 if kind=='stale' else 0),crc)
        except ValueError:pass
        else:raise RuntimeError(kind)
        try:lock.observe(message(d,12,crc),.002,.002,crc)
        except RuntimeError:pass
        else:raise RuntimeError('fault not latched')
    return 9

if __name__=='__main__':
    check_assets()
    nets=load()
    print(json.dumps(dict(scope='MEMORY_ONLY',faults=faults(),runs=[replay(nets,k,n) for k,n in
         [('flat',608),('rear',1458),('flip',527),('chain',1761)]],hardware_enabled=False),allow_nan=False))

"""Offline matched commands on unified_fsm world. No GUI, publishers, or pp5 changes."""
from pathlib import Path
import json,os,sys,hashlib,csv
import unified_fsm as u
import mujoco as mj
import numpy as np
import onnxruntime as ort
import types,concurrent.futures as cf
H=u.H
work=Path(__file__).resolve().parent
folder=Path('/home/robot/as2w-him-p9500-d04-20261228/joint01')
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
gui=work/'gui_prefix.csv'
assert sha(gui)=='bdb45747ea98e2180fc3d973f146405a19dd19ff4233739c5c02a3da7db47d47'
with gui.open() as fp:
    allrows=list(csv.DictReader(fp))
cmds=np.array([[float(i[k])for k in ['cmd_vx','cmd_vy','cmd_wz']] for i in allrows])
slices=[cmds[int(50*t)-1:int(50*t)+74]for t in [58.4,109.5]]
models={'s032':u.HIM_D04_POLICY,'d03':Path('/home/robot/as2w-him-p9500-d03-20261228/long01/ppo_0100.onnx')}
models['dag']=u.HIM_P9500_POLICY
assert sha(models['dag'])=='a3d905fe53510bc7b20bff75b20860e3a9031bba5b77106ba2ac10395b1792e0'
assert sha(models['s032'])=='0a7eb83504e6b73931fd5341a6c07c129be17c956f0062a702c1a055827c0c82'
assert sha(models['d03'])=='019d7961bfbebf8695783c17157790829dfc5f57635ddbe5f2e3bc85e0def25b'
assert sha(u.H.__file__)=='c9c003a62f21645cd7e3bf86c617a07ab2bfa306c4a5b683e9dda3d397dcc3b9'
assert sha(u.WORLD_XML)=='60649aff20f5a0b2dfcad1dd78798e82561bf82c9b13a3c70d1e9a04f187f1ee'
for k,v in models.items():
    if k=='dag':
        assert json.loads(v.with_name('runtime.json').read_bytes())['actual_runtime_flags']==json.loads((folder/'student_032.runtime.json').read_bytes())['actual_runtime_flags']
    elif k not in ['dag2','s032']:
        a=json.loads(v.with_suffix('.runtime.json').read_bytes())
        assert a['onnx_sha256']==sha(v) and a['actual_runtime_flags']==json.loads((folder/'student_032.runtime.json').read_bytes())['actual_runtime_flags']
if not __debug__:raise RuntimeError('verification requires assertions')
assert sha(u.__file__)=='b46480087b654fc353ced93a4612406fccef1bacdb403121d3fb55524f25ca82'
runtime_files={'s032':models['s032'].with_name('runtime.json'),'dag':models['dag'].with_name('runtime.json'),'d03':models['d03'].with_suffix('.runtime.json')}
runtime_shas={k:sha(p) for k,p in runtime_files.items()}
assert runtime_shas==dict(s032='44e2f1815ab5088627abd4ea918fdec7b4a32a28b7c51c1a4fc3a74113a5fca9',dag='ed8eafb9bca2da19e677dbd6eef4b9601c2194381da21007e126b4988aac2c42',d03='075d217c03795a312607beccb94bec3f5dc8910511bd4446e1885f1e322b8d37')
flags=json.loads(runtime_files['s032'].read_text())['actual_runtime_flags']
assert flags['heading_assist']==flags['slope_heading_assist']==False and flags['wheel_action_cap'] is None
assert flags['hip_sign']==[1]*4 and flags['frequency_hz']==[50,200] and flags['wheel_collision']=='mesh'
SUITE='a,a0,b,b0,turn,chatter,pulse,slow,slowturn,brake,mixed,zero,wideA,wideB,wideturn,climb,climbturn,rev,revturn,up60,up80,upturn,chain,chainB,flatstop,flatback,flatyaw,flatturn,flatvy,flatarc,up45,upcurve,upflip,after,afterB,upstop,flatstop2,restart,rbrake,lowhigh,highlow,square,widebrake,flatpulse,flatflip'.split(',')
def init(mesh):
    global s,d,m,agents,ids,x0,plane,normal
    s=H.StrictRunner(str(u.WORLD_XML),H.CONTRACTS[u.CONTRACT])
    s.contact_scan=u.contact_scan_all_terrain(s)
    d=s.data;m=s.model
    inst=types.SimpleNamespace(sim=s)
    u.UnifiedFSM._set_gains(inst,'f160')
    u.UnifiedFSM._set_wheel_limit(inst,'him_p9500_d04')
    ids=np.array([m.body(i).id for i in H.WHEELS])
    assert m.opt.timestep==.005 and abs(sum(m.body_mass)-27.512)<1e-4
    for name in H.WHEELS:
        np.testing.assert_allclose(m.actuator_forcerange[s.aid[name]],[-flags['wheel_force_range'],flags['wheel_force_range']])
        assert not m.actuator_ctrllimited[s.aid[name]]
        np.testing.assert_allclose(m.actuator_ctrlrange[s.aid[name]],[-1000,1000])
        for suffix in ['_mesh_col','_wheel_cyl']:
            g=m.geom(name+suffix)
            assert int(g.contype[0])==int(g.conaffinity[0])==1
            if mesh and suffix=='_wheel_cyl':g.contype[0]=g.conaffinity[0]=0
    s.reset()
    geom=d.geom('long_stair_ramp')
    normal=geom.xmat.reshape(3,3)[:,2].copy()
    plane=np.dot(geom.xpos,normal)+m.geom('long_stair_ramp').size[2]
    x0=(plane-normal[2]*1.35)/normal[0]
    assert abs(x0+.7)<.005
    agents={k:u.W2Pilot(s,str(v))for k,v in models.items()}

from pp5 import Transition
import pp5 as mix
def run(job):
    mode,case,seed=job
    profile=case
    stair=case in ('up60','up80','up45','upcurve','upflip','upstop','upturn','chain','chainB')
    combo=case in ('chain','chainB')
    flat=case.startswith('flat')
    wide=case.startswith('wide')
    rev=case.startswith('rev')
    direct=case.startswith('climb')
    r=np.random.default_rng(seed)
    dx,dy,dyaw=r.uniform(-1.,1.,3)*[.035,.028,.025]
    start,y0,z0,ang=(-5.35 if stair else -1.10,-5.2,.458 if stair else 1.808,0.)
    cx,cy,cz=1.284,-5.2,.6276
    ramp='long_stair_ramp'
    if flat:start,y0,z0=-3.,-8.25,.458
    if wide:start,y0,z0=6.4,-10.2,1.258;ramp='wide_stair_ramp'
    if direct:start,z0,ang=4.2,.458,np.pi
    if rev:ang=np.pi
    mj.mj_resetData(m,d)
    s.reset(x=start+dx,y=y0+dy,z=z0,yaw=ang+dyaw)
    A=Transition(agents['s032'],agents['dag'],agents['d03'],mode)
    gid=d.geom(ramp)
    no=gid.xmat.reshape(3,3)[:,2].copy()
    plane0=gid.xpos@no+m.geom(ramp).size[2]
    start_s=6.8 if wide else -.7
    end_s=9.8 if wide else 3.3
    ywidth=1 if wide else .8
    t0=None; end='timeout'; arrived=0; plateau=False
    arr=[];prev=None;stop_at=None
    for t in range(1300 if combo else 900 if stair else 470 if flat else 610):
        x,y,z=d.qpos[:3]
        v=np.array([.6 if profile=='up60' else .8,0.,0.]) if t>=60 else np.zeros(3)
        if t>=60 and profile in ('slow','slowturn'):v[0]=.4
        if t>=60 and profile=='up45':v[0]=.45
        if t>=60 and profile in ('brake','restart','rbrake'):v[0]=.65
        if t>=60 and profile=='lowhigh':v[0]=.4
        if rev:v[0]*=-1
        if t0 is None and (x>=start_s+.8 if not (flat or direct) else (t>=108 if flat else x<=2.7)):t0=t
        if t0 is not None:
            i=t-t0
            if profile in ['a','a0','b','b0','afterB','chainB','wideA','wideB']:
                sig=slices[int(profile in ['b','b0','afterB','chainB','wideB'])]
                if i<len(sig):v=sig[i].copy()
                if profile.endswith('0'):v[2]=0
            if profile in ('turn','wideturn','slowturn','flatturn','revturn','climbturn','chain') and i<120:
                v[2]=[.55,0,-.55,0][i//30]
            if profile in ('brake','restart','rbrake') and 6<=i<52:v[:]=0
            if profile in ('restart','rbrake') and 52<=i<80:v[2]=.55 if profile=='restart' else -.55
            if profile in ('lowhigh','highlow'):
                v[0]=.4 if profile=='highlow' else .8
                if i<100:v[2]=.55*(-1)**(i//25)
            if profile=='square' and i<120:v[2]=1.0*(-1)**(i//15)
            if profile=='widebrake' and 0<=i<48:v[:]=0.
            if profile=='flatflip':v[:]=[(-1)**(i//60)*.7,0.,(-1)**(i//30)*.60]
            if profile=='flatpulse' and i<160:v[2]=.8*(-1)**(i//10)
            if profile=='slow' and i<60:v[2]=.25
            if profile=='pulse' and i<25:v[2]=-.8
            if profile=='chatter' and i<100:v[2]=.8*(-1)**(i//10)
            if profile=='mixed' and i<80:v[1:]=[.12,-.25]if i<40 else[-.12,.25]
            if profile=='flatstop' and 10<i<80:v[:]=0
            if profile=='flatarc':v[2]=.95
            if profile=='flatvy':v[:]=[0.,.24,0.]
            if profile=='flatback':v[:]=[-.65,0.,0.]
            if profile=='flatyaw':v[:]=[0.,0.,-.8]
        if profile=='upcurve' and -3.8<x<-2.6:v[2]=-.2 if x<-3.2 else .2
        if profile=='upflip' and -3.8<x<-2.6:v[2]=.25*(-1)**(t//12)
        if profile=='upturn' and -3.8<x<-2.6:v[2]=.2 if x<-3.2 else -.2
        if case=='upstop' and x>=-1.34 or case in ('after','afterB') and x>=3.82 or case=='flatstop2' and t>=145:
            if stop_at is None:stop_at=t
        if stop_at is not None:v[:]=0
        act,aux=A.action(s.parts(),v,s.default)
        if prev is None:prev=act.copy()
        leg,wheel=mix.targets(act,s.default,flags)
        s.apply_targets(leg,wheel)
        s.step(4)
        if d.warning.number.any() or not np.isfinite(d.qpos).all():raise RuntimeError('bad physics')
        x,y,z=d.qpos[:3]
        R=np.zeros(9);mj.mju_quat2Mat(R,d.qpos[3:7]);R=R.reshape(3,3)
        feet=d.xipos[ids]
        tilt=np.degrees(np.arccos(np.clip(R[2,2],-1.,1.)))
        # Evaluation only. No world coordinates, terrain labels or geometry in mix.py.
        if flat:h=z; mask=t>75
        elif stair and x<start_s:
            h=z-np.mean(np.clip(np.floor((feet[:,0]+4.2)/.3)+1,0,9)*.15)
            mask=(-4.17<x<-1.55) and not combo
        else:
            h=z-np.clip((plane0-x*no[0])/no[2],0,.8 if wide else 1.35)
            mask=start_s+.3<x<end_s-.3
        ed=not flat and abs(y-y0)>ywidth
        arr.append(np.r_[x,y,z,h,tilt,v,d.qvel[0],d.qvel[5],np.max(abs(s.get_dq()[12:])),np.max(abs(wheel)),int(mask and not ed),
          .25*np.max(abs(act[:12]-prev[:12])),10*np.max(abs(act[12:]-prev[12:])),aux, s.get_q()[2:12:3],R[:,0]@d.qvel[:3],A.smooth_wz,A.wh])
        prev=act.copy()
        if R[2,2]<.53:end='fall';break
        if ed:end='edge';break
        if stair and (feet[:,0]>-1.8).all() and (abs(feet[:,2]-1.436)<.05).all():arrived+=1
        else:arrived=0
        if arrived>=5:plateau=True
        if case in ('after','afterB','upstop','flatstop2'):
            if stop_at is not None and t-stop_at>=150:
                end='stop' if (case!='upstop' or plateau) and abs(d.qvel[0])<.12 else 'miss'
                break
        elif stair and not combo:
            if plateau:end='top';break
            if x>-.82:end='miss';break
        elif flat:
            if t>=390:end='flat';break
        elif direct:
            if x<-1.:end='climb';break
        else:
            if x>end_s+1.:end='bottom' if not combo or plateau else 'miss';break
    a=np.asarray(arr)
    b=a[a[:,12]>0]
    ok=end in ('stop','flat','top','bottom','climb')
    row=dict(mode=mode,case=case,seed=seed,n=len(a),frames=len(b),end=end,ok=ok,switches=A.mode_count,
        full_dq=float(max(a[:,10])),peak_w=float(max(a[:,15])),peak_step=float(max(a[:,13])),peak_wstep=float(max(a[:,14])),
        weight_step=float(max(a[:,17])),mix_q=float(max(a[:,18])),mix_dq=float(max(a[:,19])),tailh=float(np.median(a[-15:,3])),
        demand=float(np.max(abs(a[:,7]))),tilt=float(max(a[:,4])),peakv=float(max(abs(a[:,8]))),
        fulltrip=bool(max(np.convolve((a[:,10]>20).astype(int),np.ones(3)))>=3))
    moving=np.r_[False,abs(np.diff(a[:,15]))>0] | np.r_[False,abs(np.diff(a[:,22]))>0]
    row.update(final_x=float(a[-1,0]),stop_range=float(np.ptp(a[-75:,0])),stop_tail=float(np.ptp(a[-75:,3])),stop_speed=float(max(abs(a[-75:,8]))),yaw_sent_peak=float(max(abs(a[:,28]))),high_weight=float(max(a[:,22])),max_tilt_stop=float(max(a[-50:,4])),peak_during=float(max(a[moving,13],default=0.)),peak_wduring=float(max(a[moving,14],default=0.)),
       smoothstep=float(max(abs(np.diff(a[:,20])),default=0.)),tailfk=float(np.median(a[-25:,20])),stop_v=float(np.max(abs(a[-25:,8]))),stop_yaw=float(np.max(abs(a[-25:,9]))))
    moving |= np.r_[False,abs(np.diff(a[:,29]))>0]
    row.update(hold=float(max(a[:,29])),end_hold=float(a[-1,29]),changed_speed=float(max(abs(a[:,28]-a[:,7]))),yaw_active=int(sum(abs(a[:,7])>.03)),movement_frames=int(np.sum(moving)),peak_h_return=float(max(a[:,22])),min_end_height=float(min(a[-25:,3])),
        tail_tilt=float(max(a[-25:,4])),last_leg_delta=float(max(a[-25:,13])),final_stable_ratio=float(a[-1,15]),final_restore_ratio=float(a[-1,22]),
        transition_wheel_dq=float(max(a[moving,10],default=0.)),posture_step=float(max(abs(np.diff(a[:,22])),default=0.)),final_offset_y=float(a[-1,1]-y0))
    row.update(censored=bool(len(b)<10),stop_t=stop_at,cmd_wz_abs=float(np.mean(abs(a[:,7]))),sent_wz_abs=float(np.mean(abs(a[:,28]))),stop_3s_x=float(a[-1,0]-a[stop_at,0]) if stop_at is not None else None,
        stop_abs_xy=float(max(np.linalg.norm(a[stop_at:,:2]-a[stop_at,:2],axis=1))) if stop_at is not None else None,
        nblend=int(sum(moving)),max_dh=float(max(abs(np.diff(a[:,3])),default=0.)))
    if len(b)>=10:
        h=b[:,3]
        row.update(span=float(np.diff(np.percentile(h,[5,95]))[0]),h=float(np.median(h)),height_span_all=float(np.ptp(h)),
             trip=bool(max(np.convolve((b[:,10]>20).astype(int),np.ones(3)))>=3),minh=float(min(h)),
             yawerr=float(np.mean(abs(b[:,9]-b[:,7]))),yaw=float(max(abs(b[:,9]))),vz=float(np.mean(abs(b[:,27]-b[:,5]))),
             yawcmd_mae=float(np.mean(abs(b[:,28]-b[:,7]))),yaw_sent_mae=float(np.mean(abs(b[:,9]-b[:,28]))),
             hipflex=float(np.mean(np.min(b[:,23:27],axis=1)<-1.9)),step20=float(max(abs(h[10:]-h[:-10]))) if len(b)>10 else 0.)
    if seed==seeds[0] and save_trace:np.savez_compressed(outdir/(case+'_'+mode+'.npz'),a=a)
    return row
if __name__=='__main__':
    assert len(sys.argv)>=7 and sys.argv[2] in ('gui','mesh') and sys.argv[1].isalnum()
    outdir=work/sys.argv[1];outdir.mkdir(exist_ok=False)
    mesh=sys.argv[2]=='mesh'
    modes=sys.argv[3].split(',')
    cases=sys.argv[4].split(',')
    ss=int(sys.argv[5]);seeds=range(ss,ss+int(sys.argv[6]))
    assert len(modes)==len(set(modes)) and len(cases)==len(set(cases)) and len(seeds)>=6
    assert set(cases)<=set(SUITE) and set(modes)<={'raw','hard','pp5'}
    save_trace='save' in sys.argv
    todo=[(k,v,i)for v in cases for k in modes for i in seeds]
    result=dict(policy_id='HIM-D04-032-PP5-'+sys.argv[2].upper(),trial_seed_start=ss,modes=modes,full_suite=cases==SUITE,runtime_shas=runtime_shas,flags_source=flags,collision='mesh' if mesh else 'mesh+cylinder diagnostic only',world=sha(u.WORLD_XML),harness=sha(u.H.__file__),wrapper=sha(u.__file__),models={k:sha(p)for k,p in models.items()},
        probe=sha(__file__),policy=sha(mix.__file__),gui=sha(gui),mj=mj.__version__,ort=ort.__version__,mesh=mesh,sim_only=True,
        continue_training=False,promotable=False,rows=[])
    with cf.ProcessPoolExecutor(int(os.environ.get('POOL','3')),initializer=init,initargs=(mesh,))as pool:
        for z in pool.map(run,todo):
            result['rows'].append(z)
            if len(result['rows'])%(len(seeds)*len(modes))==0:
                r=result['rows'][-len(modes)*len(seeds):]
                print(z['case'],[(mode,sum(y['ok'] for y in r if y['mode']==mode),sum(y.get('trip',False)for y in r if y['mode']==mode),round(float(100*np.median([y['span'] for y in r if y['mode']==mode and 'span'in y])),1))for mode in modes],flush=True)
    assert [(z['mode'],z['case'],z['seed'])for z in result['rows']]==todo
    (outdir/'results.json').write_text(json.dumps(result,allow_nan=False))

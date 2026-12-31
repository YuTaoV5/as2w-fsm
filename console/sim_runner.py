"""Isolated Windows worker. Only imports the offline FSM03, never a field session."""
import json
import sys
from domain import ROOT,decode,mask,parse,require,speeds,validate,revision,catalog
from models import FIELD,EXTRA,build

def run(request):
    p=validate(request['profile'])
    require(build()==catalog(),'权重或合同已变动，请重建清单')
    action=decode(p,request['combo'])
    axes,cmd=speeds(p,request['axes'],request['boost'])
    require(type(request['boost'])==bool,'无效全速开关')
    require(type(request['seed'])==int and 101<=request['seed']<=106,'种子只支持 101–106')
    seed=request['seed']
    sys.path[:0]=[str(FIELD),str(FIELD.parent/'tests'),str(ROOT.parent/'local/windows-sdk'),
                  str(ROOT.parent/'sim')]
    import numpy as np
    import sim,net,fsm
    from release_check import validate as check
    r=check(FIELD)
    require(r['release_kind']=='offline_replay' and r['accepted_scopes']==[],'需要离线 FSM03')
    sim.ROOT=ROOT.parent/'sim'
    result=dict(revision=revision(p),scope='SIM_ONLY',action=action,seed=seed,model=p['model'])
    if action.startswith('am'):
        import am7_run
        row=am7_run.run((int(action[2:]),'wide',seed,False,False))
        result.update(ok=row['ok'],events=row['events'],fault=row.get('reason',''),steps=row['steps'],
                      model=action,source='STAND · AM7')
        return result

    require(action in ('flat','boost','return','flip','rear','getup','stop'),'选择动作')
    nets=net.load()
    if p['model']!='model_2250':
        import onnxruntime as ort
        opts=ort.SessionOptions()
        opts.intra_op_num_threads=opts.inter_op_num_threads=1
        path=EXTRA/p['model']/'policy.onnx'
        nets['flat'].ort=ort.InferenceSession(str(path),opts,providers=['CPUExecutionProvider'])

    # Change only the simulated FLAT input, preserving the original neutral and Y guards.
    actual=[]
    class DebugFlat(fsm.Flat):
        def step(self,x,u):
            full=(w.f.keys==fsm.R1)
            gain=1 if full else .70
            ratios=[p['reverse'] if u[0]<0 else p['forward'],p['side'],p['yaw']]
            if full and p['boost']:ratios=[100]*3
            adjusted=u*(np.array(ratios)/100/gain)
            plan=super().step(x,adjusted)
            if np.linalg.norm(adjusted)<=self.dead:adjusted=np.zeros(3)
            before=float(max(abs(plan.target[12:])))
            plan.target[12:]*=p['wheel']/100
            actual.append((adjusted.tolist(),before,float(max(abs(plan.target[12:])))))
            return plan

    fsm.Flat=DebugFlat
    w=sim.Sim(nets,seed)
    def remote(x,raw,stamp):
        import struct
        hdr,key,lx,rx,ry,tr,ly=struct.unpack_from('<2sH5f',raw)
        require(hdr==b'\x55\x51','模拟遥控器格式错误')
        vec=np.array([ly,-lx,-rx,ry,tr])
        return w.f.tick(x,key,np.where(abs(vec)<=p['deadzone']/100,0,vec),stamp)
    w.f.remote_tick=remote
    def press(key):
        return mask(decode(p,p['bindings'][key]))
    w.wait(20)
    if action=='stop':
        w.step(press('stop'))
    else:
        w.step(press('getup'))
        if w.until('STAND',310):
            w.wait(35)
            if action=='rear':
                w.step(fsm.L1)
                w.step(press('rear'))
                if w.until('GLIDE',510):
                    for _ in range(500):
                        w.step()
                        if w.f.state!='GLIDE':break
                        if w.f.stable>=25 and w.f.quiet>=15:
                            w.step(press('return'))
                            w.wait(560)
                            break
                    if w.f.state=='GLIDE':result['reason']='未满足双足落地条件或回站请求未被接受'
            elif action!='getup':
                w.step(press('flat'))
                w.wait(30)
                full=request['boost'] or action=='boost'
                for _ in range(85):
                    if w.f.state!='FLAT':break
                    w.step(press('boost') if full else 0,axes)
                if action=='flip':
                    w.step(fsm.L1)
                    w.step(fsm.L1|fsm.R1)
                    for _ in range(160):
                        if w.f.state in ('STOP','FLIP'):break
                        w.step(press('flip'))
                    w.wait(260)
                else:
                    w.wait(115)
                    w.step(press('return'))
                    w.wait(85)
    phases=[e[1] for e in w.f.events]
    target={'rear':'LAND','getup':'GETUP','flip':'FLIP','stop':'STOP'}.get(action,'RETURN')
    ok=target in phases and w.f.state==('STOP' if action=='stop' else 'STAND')
    result.update(ok=ok,events=w.f.events,steps=w.t,final=w.f.state,fault=w.f.fault,
                  source='WAIT · wide.xml',peak=max(row[-1] for row in w.rows),
                  min_up=min(row[-2] for row in w.rows),metrics=w.by_state)
    if actual:
        result.update(command=max(actual,key=lambda r:np.linalg.norm(r[0]))[0],
                      before=max(a[1] for a in actual),after=max(a[2] for a in actual))
    return result

if __name__=='__main__':
    try:
        print(json.dumps(run(parse(sys.stdin.buffer.read())),allow_nan=False,default=lambda v:v.item()))
    except Exception as exc:
        print(json.dumps(dict(error=str(exc)[:300] or type(exc).__name__)))
        sys.exit(1)

"""Check exported HIM students and attach self-contained runtime metadata."""
from models import *
import onnx
def pack():
    meta=read(B/'export/export.json')
    m=read('eval02/summary.json')
    assert set(m['students'])=={'bc','dag1','dag2'}
    assert m['lock']==sha('LOCK.sha256') and m['eval_sha']==sha('check_students.py')
    rows={}
    for k in ('parent','teacher','bc','dag1','dag2'):
        folder=Path('baselines' if k in ('parent','teacher') else 'eval02')
        r=read(folder/(k+'.json'))
        assert r['tag']==k and sha(folder/(k+'.npz'))==r['trace']
        assert len(r['rows'])==len({z['idx'] for z in r['rows']})==274
        d=np.load(folder/(k+'.npz'),allow_pickle=False)['data']
        assert d.shape==(650,274,43) and np.isfinite(d).all()
        stats={}
        for direc in ('stair+','stair-'):
            ids=[z['idx'] for z in r['rows'] if z['lane'].startswith(direc)]
            batches=[]
            for i in ids:
                trial=r['rows'][i]
                t=d[:trial['end'],i]
                w=t[(t[:,10]>=1.)&(t[:,10]<2.8)]
                if not len(w):continue
                support=w[:,5:9]>0; count=support.sum(1)
                good=count>0
                h=w[:,12]-(w[:,13:25].reshape(-1,4,3)[:,:,2]*support).sum(1)/np.maximum(count,1)+.086
                deep=w[:,27:37:3][support]<-1.9
                batches.append(dict(single=bool((count==1).any()),zero=bool((count==0).any()),root=float(np.median(h[good])) if good.any() else None,
                    deep=float(np.mean(deep)) if len(deep) else None,calf_peak=float(w[:,37:41].max())))
            stats[direc]=dict(valid_windows=len(batches),single=sum(z['single'] for z in batches),zero=sum(z['zero'] for z in batches),
              deep_ratio_mean=float(np.mean([z['deep'] for z in batches if z['deep'] is not None])),
              root_median=float(np.median([z['root'] for z in batches if z['root'] is not None])),
              max_calf_net_N=max(z['calf_peak'] for z in batches))
        rows[k]=dict(**r['summary'],stance=stats)
        if k in ('parent','teacher'):continue
        f=Path('fit01')/k
        pt=f.with_suffix('.pt')
        sx=f.with_suffix('.onnx')
        mdata=read(f.with_suffix('.manifest.json'))
        assert sha(pt)==r['model']==mdata['pt'] and sha(sx)==mdata['onnx']
        assert mdata['lock']==m['lock'] and mdata['actual_runtime_flags']==U
        assert mdata['student']==sha(P) and mdata['teacher']==sha(T)
        sd=load(pt)['model_state_dict']
        src=load(P)['model_state_dict']
        assert sd.keys()==src.keys() and all(torch.equal(v,src[key]) for key,v in sd.items() if not key.startswith(('him.actor.','head.f.')))
        onnx.checker.check_model(str(sx))
        sess=session(sx)
        assert sess.get_inputs()[0].shape[-1]==342 and sess.get_outputs()[0].shape[-1]==16
        assert len(sess.get_inputs())==len(sess.get_outputs())==1
        v=m['students'][k]
        assert v['metrics']==r['summary'] and v['parity']<1.e-5 and v['frames']>2000
        out={key:meta[key] for key in ('wheel_velocity_observation','wheel_frame_indices_zero_based','max_wheel_surface_speed_mps','max_wheel_action_abs',
            'leg_action_alpha','wheel_gain_baked','wheel_velocity_scale','obs_frame','history','hist_dim','actor_in','actions','encoder_cmd_blind','masked_channels',
            'actual_runtime_flags','time_critic','promotable','sim_only','heading_assist','postprocess','architecture','hold','continue_training')}
        out.update(architecture="P1_500 HIM342, frozen command-masked estimator, distilled actor and existing Head24. One 342 to 16 network.",policy_id=mdata['policy_id'],ckpt=str(pt.resolve()),model_sha=sha(pt),parent_pt=sha(P),parent_onnx=sha(B/'export/policy.onnx'),
          teacher_pt=sha(T),teacher_at_inference=False,phase_at_inference=False,critic='unchanged P1_500, not fitted to new actor',
          mode='distillation',onnx_bytes=sx.stat().st_size,onnx_sha256=sha(sx),training_contract=m['lock'],parity_max_abs_err=v['parity'],
          parity_frames=v['frames'],observation='gyro_body*.25, gravity_body, cmd*[2,2,.25], q-q0 (wheel slots zero), measured dq*.05, previous executed action',
          history_order='newest_first',reset='repeat first frame six times, zero previous action',q0=F['q0'],state_sign=[1]*16,target_sign=[1]*16,
          input_name=sess.get_inputs()[0].name,output_name=sess.get_outputs()[0].name)
        dest=Path('fit01')/(k+'.runtime.json')
        if not dest.exists():write(dest,out)
        assert read(dest)==out
    if not Path('metrics.json').exists():write('metrics.json',rows)
    assert read('metrics.json')==rows
    print('verified',sha('metrics.json'))
    print(rows['dag2']['stance'])
if __name__=='__main__':pack()

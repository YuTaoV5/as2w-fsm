"""Read-only H3-format bundle inspection. No user code, ONNX inference, DDS or hardware."""
from pathlib import Path
import argparse, hashlib, json, math, sys
import yaml
import onnx

FILES = {
    'contract.json':'242d17a05a3bddc4ef920a08c9dae579ff4fc7431c8b85160b2d04e29f9e9806',
    'model/exported/policy.onnx':'86072186e56beaeb964f182f3492f741b4ddad2e09608400c17f4a53272234d0',
    'model/params/deploy.yaml':'111135118fdc078ca6ec8bdcc39be12c054739cbfa76b1856525b4dea5c62bdb',
    'stand_trajectory_official.csv':'c1977317b9d1f92abcd49e0137af1d51d88abeb7b422ad1faf8751518bb20bbe',
    'unitree58_measured.map':'f33fcae4d72e353efdb3d9b727b131fa72965890b9c5f97be14b1d58c3de598c',
}
SLOTS=[3,4,5,0,1,2,9,10,11,6,7,8,13,12,15,14]
def require(cond,msg):
    if not cond: raise ValueError(msg)

def unique(items):
    result={}
    for k,v in items:
        require(type(k) is str and k not in result,'invalid or repeated key')
        result[k]=v
    return result

class Safe(yaml.SafeLoader):
    def construct_mapping(self,node,deep=False):
        self.flatten_mapping(node)
        return unique(self.construct_pairs(node,deep=deep))

def clean(d):
    if isinstance(d,dict): return {k:clean(v) for k,v in d.items()}
    if isinstance(d,list): return [clean(v) for v in d]
    require(d is None or type(d) in (str,bool,int) or (type(d) is float and math.isfinite(d)),'nonfinite/invalid data')
    return d

def compare(a,b,path='flags'):
    require(type(a) is type(b),'type mismatch '+path)
    if isinstance(a,dict):
        require(list(a)==list(b),'missing, extra or reordered fields '+path)
        for k in a: compare(a[k],b[k],path+'.'+k)
    elif isinstance(a,list):
        require(len(a)==len(b),'length mismatch '+path)
        for i,x in enumerate(a): compare(x,b[i],path+'['+str(i)+']')
    else: require(a==b,'value mismatch '+path)

def inspect(root, pins=None):
    expected=FILES.copy()
    if pins is not None:
        require(set(pins)==set(FILES),'five independently verified pins required')
        for k in ('unitree58_measured.map','stand_trajectory_official.csv'):
            require(pins[k]==FILES[k],'different map or getup needs a separate adapter')
        expected.update(pins)
    raw={}
    for name,sha in expected.items():
        path=(root/name).resolve(strict=True)
        require(path.is_relative_to(root) and path.is_file(),'invalid asset path')
        raw[name]=path.read_bytes()
        require(hashlib.sha256(raw[name]).hexdigest()==sha,'SHA mismatch '+name)
    c=clean(json.loads(raw['contract.json'],object_pairs_hook=unique))
    flags=c['actual_runtime_flags']
    compare(flags,clean(yaml.load(raw['model/params/deploy.yaml'],Loader=Safe)))
    compare(SLOTS,flags['joint_ids_map'],'slots')
    for k in ('state_sign','target_sign'):compare([1]*16,flags[k],k)
    require(flags['step_dt']==.02,'different cadence')
    for k in ('stiffness','damping','default_joint_pos'):
        require(len(flags[k])==16 and all(type(x) in (int,float) for x in flags[k]),k)
    require(list(flags['observations'])==['base_ang_vel','projected_gravity','velocity_commands','joint_pos_rel',
             'joint_vel_rel','last_action','heading_error','gait_phase'],'different observation order')
    require(all(o['history_length']==10 for o in flags['observations'].values()),'different history')
    require(isinstance(flags['policy_id'],str) and flags['policy_id'].strip(),'missing policy_id')
    if expected!=FILES:require(flags['policy_id']!='H3-SIM-r01','new assets reuse frozen policy_id')
    for k in ('hardware_enabled','sim_only'):
        require(type(c[k]) is bool and flags[k] is c[k],'conflicting '+k)
    require(type(c['promotable']) is bool,'promotable')
    graph=onnx.load_model_from_string(raw['model/exported/policy.onnx'])
    require(not any(t.data_location==onnx.TensorProto.EXTERNAL for t in graph.graph.initializer),'external data')
    onnx.checker.check_model(graph)
    for group,name,shape in [(graph.graph.input,'obs',[1,560]),(graph.graph.output,'actions',[1,16])]:
        require(len(group)==1 and group[0].name==name,name)
        x=group[0].type.tensor_type
        require(x.elem_type==onnx.TensorProto.FLOAT and [d.dim_value for d in x.shape.dim]==shape,'interface '+name)
    holds=[k for k,v in [('sim_only',c['sim_only']),('hardware_disabled',not c['hardware_enabled']),
                         ('not_promotable',not c['promotable'])] if v]
    return dict(scope='OFFLINE_METADATA_ONLY',policy_id=flags['policy_id'],sha256=expected,holds=holds,
                release_review_required=True,motion_authorized=False)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('root',type=Path)
    p.add_argument('--pins',type=Path,help='trusted external JSON mapping relative path to SHA256')
    a=p.parse_args()
    try:
        pins=None
        if a.pins:
            pins=json.loads(a.pins.read_bytes(),object_pairs_hook=unique)
            require(isinstance(pins,dict),'invalid pins')
        info=inspect(a.root.resolve(strict=True),pins)
        print(json.dumps(info,ensure_ascii=False))
        return 3 if info['holds'] else 0
    except Exception as exc:
        print(json.dumps(dict(scope='ABORT',reason=str(exc)[:220],motion_authorized=False)))
        return 2

if __name__=='__main__':
    sys.exit(main())

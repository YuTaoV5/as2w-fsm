"""Windows-only registry builder. Model bytes never travel through HTTP."""
import os
import re
import sys
from pathlib import Path
import yaml
from domain import ROOT, ACTIONS, digest, packed, parse, require, catalog

FIELD=ROOT.parent/'build/releases/sim03/field'
FLAT=FIELD/'assets/flat'
BANK=ROOT.parent/'build/交付包'/'AS2W-AnyMotion10-Orin-Deploy-r1'
EXTRA=ROOT.parent/'weights/custom'
ACTORS=[
    ('model_2250','平地行走','flat/exported/policy.onnx','flat/params/deploy.yaml','560'),
    ('rise_v64','四足转双足','risev64m23000/policy.onnx','risev64m23000/deploy.yaml','53'),
    ('glide_d','双足滑行','../glide_d.onnx','mode2glide5000/deploy.yaml','50 + 500 + 3'),
    ('land_mode2','双足转四足','landmode2/policy.onnx','landmode2/deploy.yaml','53'),
    ('dr199','后空翻','dr199/policy.onnx','dr199/deploy.yaml','57')]

def sha(p):
    return digest(p.read_bytes())

def config(folder,extra=False):
    yaml_file=folder/('deploy.yaml' if extra else 'params/deploy.yaml')
    flags=parse((folder/'contract.json').read_bytes())['actual_runtime_flags']
    require(packed(flags)==packed(yaml.safe_load(yaml_file.read_bytes())),'deploy.yaml 与 actual_runtime_flags 不一致')
    return flags

def inspect_extra(folder,base):
    import onnx
    require(re.fullmatch('[A-Za-z0-9_-]{1,48}',folder.name),'模型目录名只用英文、数字、下划线、短横线')
    flags=config(folder,True)
    require(type(flags.get('policy_id'))==str and flags['policy_id'].strip(),'缺少 policy_id')
    def semantics(x):
        return packed({k:v for k,v in x.items() if k!='policy_id'})
    require(semantics(flags)==semantics(base),'与 FSM03 平地接口或运行合同不一致，请使用独立适配器')
    path=folder/'policy.onnx'
    require(0<path.stat().st_size<128*1024*1024,'模型大小异常')
    model=onnx.load_model_from_string(path.read_bytes())
    require(all(t.data_location!=onnx.TensorProto.EXTERNAL for t in model.graph.initializer),'只支持单文件模型')
    onnx.checker.check_model(model)
    for items,name,size in [(model.graph.input,'obs',560),(model.graph.output,'actions',16)]:
        require(len(items)==1 and items[0].name==name,'错误的张量名')
        t=items[0].type.tensor_type
        require(t.elem_type==1 and [d.dim_value for d in t.shape.dim]==[1,size],'需要 float32 [1,%s]'%size)
    return dict(id=folder.name,label='新增平地候选',sha=sha(path),contract=sha(folder/'contract.json'),
                inputs='560',selectable=True,policy=flags['policy_id'])

def build():
    base=config(FLAT)
    cmd=base['commands']['base_velocity']
    models=[]
    for k,label,file,yml,width in ACTORS:
        p=FIELD/'assets'/file
        models.append(dict(id=k,label=label,inputs=width,sha=sha(p),selectable=k=='model_2250',
                           contract=sha(FIELD/'assets'/yml)))
    for k,(label,_) in ACTIONS.items():
        if k.startswith('am'):
            models.append(dict(id=k,label=label,inputs='10 × 60 + 470',sha=sha(BANK/'models'/k[2:] /'policy.onnx'),
                               contract=sha(BANK/'SHA256SUMS'),selectable=False))
    if EXTRA.exists():
        for folder in sorted(EXTRA.iterdir()):
            if not folder.is_dir() or not (folder/'task.json').is_file():continue
            require(not folder.is_symlink(),'不跟随链接')
            entry=inspect_extra(folder,base)
            require(not any(m['id'].lower()==entry['id'].lower() for m in models),'模型 ID 冲突')
            frozen=parse((folder/'task.json').read_bytes())
            require(frozen['scope']=='sim_only' and frozen['id']==folder.name and
                    all(sha(folder/f)==frozen['sha256'][f] for f in ('policy.onnx','deploy.yaml','contract.json')),
                    '本地权重已变化，请用新 ID 重新注册')
            models.append(entry)
    return dict(models=models,ranges=[cmd['ranges'][k] for k in ('lin_vel_x','lin_vel_y','ang_vel_z')],
                zero=cmd['zero_threshold'],fsm=sha(FIELD/'fsm.py'),sim=sha(FIELD/'orin_release.json'),
                flags=sha(FLAT/'contract.json'),
                simulator=sha(ROOT.parent/'sim/sim.py'))

if __name__=='__main__':
    c=build()
    if sys.argv[1:]==['--check']:
        require(c==catalog(),'清单有变化，请复核后重新生成')
    else:
        require(not sys.argv[1:],'usage: python models.py [--check]')
        import json
        tmp=ROOT/'catalog.json.tmp'
        tmp.write_text(json.dumps(c,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
        os.replace(tmp,ROOT/'catalog.json')
    print(len(c['models']),'models. Catalog',digest(packed(c)))

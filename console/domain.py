"""Configuration, button events and replay. Python 3.8, no robot SDK."""
import datetime
import hashlib
import json
import math
import os
import re
import tempfile
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
ACTIONS = {
    'getup': ('四足起身','A'), 'flat': ('平地行走','B'), 'return': ('回站 / 长按收车','Y'),
    'boost': ('按住全速','R1'), 'rear': ('双足滑行','L1+B'), 'flip': ('DR199 后空翻','L1+R1+Y'),
    'stop': ('停止','X'), 'am094': ('后空翻','L1+Down'), 'am096': ('后空翻两周','R1+Down'),
    'am097': ('前空翻','L1+Up'), 'am100': ('原地跳跃','R1+Up'), 'am101': ('跳转 180°','R1+Right'),
    'am103': ('左侧翻','L1+Left'), 'am104': ('右侧翻','L1+Right')}
BITS = dict(L1=2,R1=1,A=256,B=512,X=1024,Y=2048,Up=4096,Right=8192,Down=16384,Left=32768)
OPTIONS = [p+k for p in ('','L1+','R1+','L1+R1+') for k in ('A','B','Y','Up','Right','Down','Left')]
DEFAULTS = ROOT / 'debug.json' if (ROOT / 'debug.json').is_file() else ROOT.parent / 'config/debug.json'

def require(ok,msg):
    if not ok:
        raise ValueError(msg)

def packed(obj):
    return json.dumps(obj,sort_keys=True,ensure_ascii=False,allow_nan=False,separators=(',',':')).encode()

def digest(data):
    return hashlib.sha256(data).hexdigest()

def unique(pairs):
    require(len(dict(pairs))==len(pairs),'JSON 有重复字段')
    return dict(pairs)

def parse(data):
    return json.loads(data,object_pairs_hook=unique)

BASE = parse(DEFAULTS.read_bytes())

def catalog():
    return parse((ROOT/'catalog.json').read_bytes())

def number(n,lo,hi):
    return type(n) in (int,float) and lo<=n<=hi and math.isfinite(n)

def validate(p):
    require(type(p)==dict and p.keys()==BASE.keys(),'配置项不全或版本不匹配')
    require(type(p['name'])==str and 0<len(p['name'].strip())<=40 and p['name'].isprintable(),'请输入 1–40 字的配置名称')
    require(p['model'] in [m['id'] for m in catalog()['models'] if m.get('selectable')],'权重未通过同合同检查')
    for k in ('forward','reverse','side','yaw','wheel','deadzone'):
        require(type(p[k])==int and 0<=p[k]<=(30 if k=='deadzone' else 100),'参数越界 '+k)
    require(type(p['boost'])==bool,'全速开关格式错误')
    b=p['bindings']
    require(type(b)==dict and b.keys()==ACTIONS.keys(),'按键缺失')
    used={}
    for key,combo in b.items():
        allowed = ['X'] if key=='stop' else ['L1','R1'] if key=='boost' else OPTIONS
        require(combo in allowed,'不支持的按键 '+key)
        if key=='flip':
            require(combo.startswith('L1+R1+'),'DR199 保留双肩键前缀')
        if key.startswith('am') or key=='rear':
            require('+' in combo,'双足和 AnyMotion 需肩键组合')
        if combo in used:
            raise ValueError(combo+' 同时分配给 '+ACTIONS[used[combo]][0]+' 和 '+ACTIONS[key][0])
        used[combo]=key
    return p

def decode(p,combo):
    for key,value in p['bindings'].items():
        if combo==value:
            return key
    if combo=='':return 'idle'
    raise ValueError('未绑定按键')

def mask(action):
    return sum(BITS[k] for k in ACTIONS[action][1].split('+')) if action!='idle' else 0

def translate(p,bits):
    """Translate one complete button sample to a preview action, with X precedence."""
    require(type(bits)==int and 0<=bits<=65535,'按键掩码错误')
    if bits & BITS['X']:return 'stop'
    if not bits:return 'idle'
    for action,combo in p['bindings'].items():
        if bits==sum(BITS[k] for k in combo.split('+')):
            return action
    return 'unbound'

def speeds(p,axes,full):
    require(type(axes)==list and len(axes)==3 and all(number(v,-1,1) for v in axes),'摇杆需在 ±1 之间')
    clean=[0 if abs(v)<=p['deadzone']/100 else v for v in axes]
    fields=('forward' if clean[0]>=0 else 'reverse','side','yaw')
    c=catalog()
    cmd=[v*(abs(limits[0]) if v<0 else limits[1])*(1 if full and p['boost'] else p[key]/100)
         for v,key,limits in zip(clean,fields,c['ranges'])]
    return clean,([0,0,0] if math.sqrt(sum(x*x for x in cmd))<=c['zero'] else cmd)

def baseline(c):
    return dict(c,models=[m for m in c['models'] if not m.get('policy')])

def revision(p):
    c=catalog()
    context=baseline(c)
    if p['model']!='model_2250':
        context['candidate']=next(m for m in c['models'] if m['id']==p['model'])
    return digest(packed([p,context]))[:16]

class Conflict(ValueError):
    pass

class Store:
    """Immutable content-addressed profiles, single atomic active pointer."""
    def __init__(self,path):
        self.root=Path(path)/digest(packed([baseline(catalog()),validate(BASE)]))[:16]
        self.root.mkdir(parents=True,exist_ok=True)
        self.pointer=self.root/'active'
        self.lock=threading.RLock()
        if not self.pointer.exists():
            self.save(BASE,None)

    def write(self,path,data):
        with tempfile.NamedTemporaryFile(dir=self.root,delete=False) as f:
            f.write(data)
            f.flush()
            os.fsync(f.fileno())
        os.replace(f.name,path)

    def load(self,i):
        require(type(i)==str and re.fullmatch('[0-9a-f]{16}',i),'无效版本号')
        p=validate(parse((self.root/(i+'.json')).read_bytes()))
        require(revision(p)==i,'版本文件被修改')
        return p

    def status(self):
        with self.lock:
            i=self.pointer.read_text().strip()
            files=sorted(self.root.glob('*.json'),key=lambda f:f.stat().st_mtime,reverse=True)
            hist=[]
            for f in files:
                try:name=self.load(f.stem)['name']
                except (ValueError,KeyError):name='不可用 · 请核对模型或文件'
                hist.append(dict(id=f.stem,name=name,
                    time=datetime.datetime.fromtimestamp(f.stat().st_mtime,datetime.timezone.utc).isoformat(timespec='seconds')))
            return dict(id=i,profile=self.load(i),history=hist)

    def save(self,p,base):
        with self.lock:
            old=self.pointer.read_text().strip() if self.pointer.exists() else None
            if old!=base:
                raise Conflict('当前版本已改变，请先导出草稿并刷新')
            i=revision(validate(p))
            path=self.root/(i+'.json')
            if not path.exists():
                self.write(path,packed(p))
            self.load(i)
            self.write(self.pointer,i.encode())
            return self.status()

def files(board):
    roots={'GLIDE-R2':'as2w_r08_fsm03_glide_r2_20261231',
           'AM7':'as2w_r08_fsm03_am7_hw_20261231','FSM03':'as2w_r08_fsm03_20261230','r08':'as2w_r08_fsm_20261230'}
    found={}
    for group,name in roots.items():
        d=Path.home()/name if board else ROOT.parent/'local/logs'/group
        if d.is_symlink():continue
        for f in d.glob('*trace_*-*.jsonl'):
            if f.is_file() and not f.is_symlink() and re.fullmatch(r'(?:orin_)?trace_(?:fsm|am7)-\d+\.jsonl',f.name):
                found[group+'/'+f.name]=f
    return dict(sorted(found.items(),key=lambda a:a[1].stat().st_mtime,reverse=True)[:60])

def runtime(board):
    folder=(Path.home()/'as2w_r08_fsm03_glide_r2_20261231' if board else ROOT.parent/'build/releases/glide_r2/field')
    def sha(rel):
        p=folder/rel
        if not p.is_file() or p.is_symlink() or p.stat().st_size>64000000:return None
        return digest(p.read_bytes())
    info=dict(field=sha('orin_release.json'),fsm=sha('fsm.py'),flat=sha('assets/flat/exported/policy.onnx'))
    if info['field']:
        try:
            release=parse((folder/'orin_release.json').read_bytes())
            assets=folder/'assets.json'
            require(sha('assets.json')==release['assets_sha256'],'资产清单发生变化')
            expected={'fsm':release['runtime']['fsm.py'],'flat':parse(assets.read_bytes())['flat/exported/policy.onnx']}
            info['match']=all(info[k] and v==info[k] for k,v in expected.items())
        except (OSError,ValueError,KeyError,TypeError):info['match']=False
    return info

def trace(board,selected,previous=None):
    paths=files(board)
    if not paths:return dict(files=[],rows=[],status='没有记录',id='',bad=0)
    i=selected or next(iter(paths))
    require(type(i)==str and i in paths,'记录已不存在，请刷新')
    f=paths[i]
    stat=f.stat()
    stamp=i+'@'+str(stat.st_mtime_ns)+'-'+str(stat.st_size)
    age=time.time()-stat.st_mtime
    if previous==stamp:
        return dict(unchanged=True,files=list(paths),age=round(age,1))
    rows=[]
    bad=0
    keep='event state prev t_ms tick up dqleg dqw keys stable quiet arm age feedback_ms policy_peak_ms missed fault why sent ns rc_lost rc_reconnects runtime_sha256'.split()
    with f.open('rb') as fp:
        start=max(0,stat.st_size-2097152)
        fp.seek(start)
        if start:fp.readline()
        for line in fp:
            if not line.endswith(b'\n'):continue
            try:
                r=parse(line)
                event=r.get('event')
                if type(event)!=str:raise ValueError()
                row={k:(v[:130] if type(v)==str else v) for k,v in r.items()
                     if k in keep and (type(v)==str or number(v,-1e23,1e23))}
                axes=r.get('axes')
                if event=='KEY' and type(axes)==list and len(axes)>=3 and all(number(x,-1,1) for x in axes[:3]):
                    row['axes']=axes[:3]
                rows.append(row)
            except (ValueError,TypeError,AttributeError,RecursionError):
                bad+=1
    closed=any(r['event'] in ('TX_CLOSED','ABORT','HARD_STOP') for r in rows[-16:])
    status='写端结束 / 中止' if closed else ('近期有更新' if board and 0<=age<2 else '历史记录')
    if len(rows)>3200:
        stride=math.ceil(len(rows)/2400)
        rows=[r for j,r in enumerate(rows) if r['event']!='TELEM' or not j%stride or j>=len(rows)-10]
        start=1
    return dict(files=list(paths),id=i,rows=rows[-3200:],status=status,bad=bad,stamp=stamp,
                partial=bool(start),age=round(age,1))

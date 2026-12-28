"""Single legacy HIM policy and offline P9500 oracle. No inference-time teacher input."""
import hashlib,json,sys
from pathlib import Path
import numpy as np,torch,torch.nn as nn,torch.nn.functional as fun
import onnxruntime as ort,yaml
from contract import F,ROOT
ROOTD=Path(__file__).resolve().parent
H=Path('/home/robot/as2w-op-runs-20261217/him_w2_unified_s601_r01')
B=H/'w3_r36_20261228/ckpt/export/audit30'
P=H/'w3_r26_20261227/ckpt/p_01/p1_500/model.pt'
W=Path('/home/robot/accept-as2w-20261228-amw39i/AS2W_mjlab_blind_v3/p1/B_lr/B08_h0.00_1228_0345/k9500')
T=W/'avg/model_9500.pt'
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def read(p):
    z=json.loads(Path(p).read_bytes())
    json.dumps(z,allow_nan=False)
    return z
def write(p,x):
    with Path(p).open('x') as f:json.dump(x,f,allow_nan=False,indent=2)
def load(p):return torch.load(p,map_location='cpu',weights_only=True)
def session(path):
    opts=ort.SessionOptions()
    opts.intra_op_num_threads=1;opts.inter_op_num_threads=1
    return ort.InferenceSession(str(path),opts,providers=['CPUExecutionProvider'])
assert __debug__ and sha(P)==sha(B/'model.pt')=='5731a52bc07154897143cc0a1e8fd236b3dac71b34b8026c15f704b83737f884'
assert sha(B/'export/export.json')=='3bf8b8c0a75c2d0842b9bf4272b4ccce2f8f648b9304ae2d51081350bd98e7c1'
assert sha(B/'export/policy.onnx')=='463c415aeee8f1fdc870bcd455736321a33f19573d4052a5c9a4823700a895d0'
assert sha(T)=='14c0dc228ff93a47d7c938a69326f7d9c8d566433a53e803184b6aa2b0d8d365'
assert sha(W/'package/params/deploy.yaml')=='a248edc0b6539a0e8f4c774d8b9f37c7aa03d2a635f03eca3b6c14d0dc958ab6'
assert sha(W/'package/exported/policy.onnx')=='cc21bbefb9cf0999a31b83bc48ee266da29b6609a79f657ada60e333eaf77ba8'
U=read(B/'export/export.json')['actual_runtime_flags']
V=yaml.safe_load((W/'package/params/deploy.yaml').read_text())
assert F['joint_names']==U['order'] and U['frequency_hz']==[50,200] and U['cmd_scale']==F['cmd_scale']
assert U['vel_scale']==F['wheel_scale'] and U['leg_scale']==[F['leg_scale']]*12
assert not U['heading_assist'] and not U['slope_heading_assist'] and U['hip_sign']==[1]*4 and U['wheel_action_cap'] is None
assert [U['kp_leg'],U['kd_leg'],U['kd_wheel']]==[F['leg_kp'],F['leg_kd'],F['wheel_kd']]==[55,2,2]
assert F['q0']==[-.15,.6,-1.2,.15,.6,-1.2]*2+[0]*4
def mlp(*dims):
    layers=[]
    for a,b in zip(dims,dims[1:]):layers.extend([nn.Linear(a,b),nn.ELU()])
    return nn.Sequential(*layers[:-1])
class Student(nn.Module):
    def __init__(self,path=P):
        super().__init__()
        self.him=nn.Module()
        h=self.him
        h.std=nn.Parameter(torch.zeros(16),requires_grad=False)
        h.estimator=nn.Module()
        h.estimator.encoder=mlp(342,128,64,19)
        h.estimator.target=mlp(57,128,64,16)
        h.estimator.proto=nn.Linear(16,32,bias=False)
        h.actor=mlp(76,512,256,128,16)
        h.critic=mlp(262,512,256,128,1)
        self.head=nn.Module()
        self.head.register_buffer('avg',torch.zeros(92))
        self.head.register_buffer('scale',torch.ones(92))
        self.head.f=mlp(92,192,128,64,16)
        self.load_state_dict(load(path)['model_state_dict'],strict=True)
        self.requires_grad_(False)
        mask=torch.ones(6,57)
        mask[:,6:9]=0
        self.register_buffer('mask',mask.view(1,-1),persistent=False)
    def forward(self,x):
        parts=self.him.estimator.encoder(x*self.mask)
        h=torch.cat([x[:,:57],parts[:,:3],fun.normalize(parts[:,3:],dim=-1)],1)
        a=self.him.actor(h)
        z=torch.cat([h,a],1)
        g=torch.tanh(2.*torch.relu(z[:,6:7]))*torch.tanh(16.*z[:,8:9])
        return a+g*self.head.f((z-self.head.avg)/self.head.scale)
class Teacher(nn.Module):
    def __init__(self):
        super().__init__()
        self.mlp=mlp(560,512,256,128,16)
        sd=load(T)['actor_state_dict']
        self.mlp.load_state_dict({k[4:]:v for k,v in sd.items() if k.startswith('mlp.')},strict=True)
        self.register_buffer('mu',sd['obs_normalizer._mean'])
        self.register_buffer('div',sd['obs_normalizer._std']+.01)
        self.requires_grad_(False)
    def forward(self,x):return self.mlp((x-self.mu)/self.div)
def parity(net,onnx,x):
    ortnet=session(onnx)
    y=net(torch.from_numpy(x)).detach().numpy()
    z=np.concatenate([ortnet.run(None,{ortnet.get_inputs()[0].name:row[None]})[0] for row in x])
    assert z.shape==y.shape and np.isfinite(z).all()
    return float(np.max(abs(y-z)))
def preflight():
    data=np.load(ROOT/'run/pilot01/frames.npz',allow_pickle=False)
    x=np.ascontiguousarray(data['x'].reshape(-1,6,57)[:,::-1].reshape(-1,342))
    t=np.load('/home/robot/p9500-transfer-diag-20261228/run1/frames.npz',allow_pickle=False)
    p=Student()
    err=parity(p,B/'export/policy.onnx',x)
    m=Teacher()
    errT=float((m(torch.from_numpy(t['x']))-torch.from_numpy(t['y'])).abs().max())
    print('teacher error',errT,'student error',err)
    assert len(x)==512 and len(t['x'])==642 and max(err,errT)<1e-5
    return dict(teacher=errT,student=err)
if __name__=='__main__':preflight()

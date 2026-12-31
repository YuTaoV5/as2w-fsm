from pathlib import Path
import hashlib, ctypes as ct, json
import numpy as np
ROOT=Path(__file__).resolve().parent
AS=ROOT/'assets'
MODEL={
'flat':('flat/exported/policy.onnx',('obs',),[560],'actions',16),
'rise':('risev64m23000/policy.onnx',('observation',),[53],'action',16),
'glide':('mode2glide5000/mode2_v1_5000.onnx',('observation','history','command'),[50,500,3],'issued',16),
'land':('landmode2/policy.onnx',('observation',),[53],'raw_action',16),
'flip':('dr199/policy.onnx',('obs',),[57],'action',16)}
# One immutable manifest per build. Field releases must have their own reviewed
# manifest and matching YAML, never reinterpret an H3-SIM package as hardware.
BUILD_SHA='b2111e81670838616e10af2d9ba17cd093924d686f9cc8978a4d7791ad9be455'
def verify():
    manifest=(ROOT/'assets.json').read_bytes()
    if hashlib.sha256(manifest).hexdigest()!=BUILD_SHA:raise ValueError('build manifest')
    entries=json.loads(manifest)
    for rel,sha in entries.items():
        if hashlib.sha256((AS/rel).read_bytes()).hexdigest()!=sha:raise ValueError('asset '+rel)
    if not set(m[0] for m in MODEL.values())<=set(entries):raise ValueError('manifest')
    config=json.loads((AS/'flat/contract.json').read_text())
    flags=config['actual_runtime_flags']
    sim=config['sim_only'] is True and config['hardware_enabled'] is False and config['promotable'] is False
    field=(config['sim_only'] is False and config['hardware_enabled'] is True and config['promotable'] is True
           and flags['policy_id']!='H3-SIM-r01' and len(config.get('field_transport_sha256',''))==64)
    if not (sim or field) or flags['hardware_enabled'] is not field or flags['sim_only'] is not sim:
        raise ValueError('scope')
    return config
class Net:
    def __init__(self,key,*,original=False):
        f,names,widths,out,n=MODEL[key]
        self.names,self.widths,self.out,self.n=names,widths,out,n
        path=AS/f
        if key=='glide' and not original:
            path=ROOT/'glide_d.onnx'
            if hashlib.sha256(path.read_bytes()).hexdigest()!='bce541f1d7e2cc0bd5692625a1f0cf90075fb3701fe0a1c61b53e941cfffb35d':
                raise ValueError('glide numerical variant')
        self.native=None
        if (ROOT/'libfsm_ort.so').exists():
            lib=self.native=ct.CDLL(str(ROOT/'libfsm_ort.so'))
            lib.load_net.argtypes=[ct.c_char_p]*3+[ct.c_size_t]
            lib.load_net.restype=ct.c_void_p
            lib.free_net.argtypes=[ct.c_void_p]
            lib.infer.argtypes=[ct.c_void_p,ct.c_void_p,ct.c_size_t,ct.c_void_p,ct.c_size_t]
            self.handle=lib.load_net(bytes(path),','.join(names).encode(),out.encode(),sum(widths))
            if not self.handle:raise ValueError('failed to load '+key)
        else:
            import onnxruntime as ort
            so=ort.SessionOptions()
            so.intra_op_num_threads=so.inter_op_num_threads=1
            self.ort=ort.InferenceSession(str(path),so,providers=['CPUExecutionProvider'])
            if tuple(i.name for i in self.ort.get_inputs())!=names:raise ValueError('ONNX input')
    def __del__(self):
        if getattr(self,'handle',None):self.native.free_net(self.handle)
    def __call__(self,*inputs):
        x=[np.ascontiguousarray(a,dtype=np.float32) for a in inputs]
        if [a.size for a in x]!=self.widths or not all(np.isfinite(a).all() for a in x):raise ValueError('input')
        if self.native:
            src=np.concatenate([a.reshape(-1) for a in x])
            y=np.empty(self.n,np.float32)
            if self.native.infer(self.handle,src.ctypes.data,src.size,y.ctypes.data,y.size):raise ValueError('inference')
        else:
            y=self.ort.run([self.out],{k:v.reshape((1,10,50) if k=='history' else (1,-1)) for k,v in zip(self.names,x)})[0].reshape(-1)
        if y.size!=self.n or not np.isfinite(y).all():raise ValueError('output')
        return y
def load():
    verify()
    return {k:Net(k) for k in MODEL}
def check():
    nets=load()
    for k,m in nets.items():
        if k=='flat':
            d=np.load(AS/'flat/probes_2251.npz')
            x,y=d['obs'],d['actions']
            if len(x)!=1440:raise ValueError('sample count')
            err=float(abs(np.stack([m(a) for a in x])-y).max())
            print(k,len(x),err)
            if not err<5e-5:raise ValueError('mismatch')
        else:
            r=np.random.default_rng(845)
            values=np.stack([m(*[r.standard_normal(w)*.1 for w in m.widths]) for _ in range(32)])
            path=AS/(k+'_checks.npy')
            if not path.exists():raise ValueError('no reference')
            err=float(abs(values-np.load(path)).max())
            print(k,32,err)
            if not err<5e-5:raise ValueError('mismatch')
if __name__=='__main__':check()

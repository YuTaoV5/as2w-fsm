import os,hashlib,json,csv
from pathlib import Path
import numpy as np,onnx,onnxruntime as ort
os.chdir(Path(__file__).resolve().parent)
def check(ok,s):
 if not ok:raise ValueError(s)
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
files={}
for line in Path('SHA256SUMS').read_text().splitlines():
 h,p=line.split('  ',1)
 check(not Path(p).is_absolute() and '..' not in Path(p).parts and sha(p)==h,p)
 files[p]=h
m,c=[json.loads(Path(p).read_text(encoding='utf8')) for p in ('MANIFEST.json','deploy.yaml')]
check(all(m[k]==c[k] for k in ('policy_id','model_version','model','model_sha256','motion_gate')) and m['model_version']=='v441-sim-r1' and m['motion_gate']=='CLOSED' and not c['hardware_enabled'],'contract')
check(files['v441.onnx']==m['model_sha256'] and files['v439.onnx']==m['baseline_sha256'] and all(p in files for p in m['evidence']),'identity')
g=onnx.load(m['model'],load_external_data=False)
check(not any(t.external_data for t in g.graph.initializer) and g.opset_import[0].version==17,'external/opset')
onnx.checker.check_model(g)
s=ort.InferenceSession(m['model'],providers=['CPUExecutionProvider'])
check([(i.name,i.shape,i.type) for i in s.get_inputs()+s.get_outputs()]==[(k,[1,n],'tensor(float)') for k,n in zip(['obs','memory','action','next_memory'],[342,4,16,4])],'IO')
err=0
for r in np.load('ort_smoke.npy'):
 out=s.run(None,{'obs':r[None,:342],'memory':r[None,342:346]})
 y=np.concatenate(out,1)[0]
 np.testing.assert_allclose(y,r[346:],atol=1e-5,rtol=1e-5)
 err=max(err,float(abs(y-r[346:]).max()))
rows=list(csv.DictReader(open('all441.csv')))
check(len(rows)==len({tuple(r[k] for k in ['steps','v','yaw','h','rough']) for r in rows})==120 and all(r['model']=='v441' for r in rows),'grid')
for n,ok,falls in [('4',52,6),('8',44,8)]:
 b=[r for r in rows if r['steps']==n]
 check(len(b)==60 and sum(int(r['ok']) for r in b)==ok and sum(r['cause']=='fall' for r in b)==falls,'results')
t=np.load('ort_smoke.npy')
check(t.shape[1]==366 and len(t)>100 and np.isfinite(t).all() and np.any(t[:,362]>0) and np.array_equal(t[:-1,362:],t[1:,342:346]),'tape')
print('SIM_ONLY PASS',len(files),'files, ORT max abs',err,'motion CLOSED')

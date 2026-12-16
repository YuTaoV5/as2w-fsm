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
check(all(m[k]==c[k] for k in ('policy_id','model_version','model','model_sha256','motion_gate')) and m['model_version']=='v398-sim-r1' and m['motion_gate']=='CLOSED' and not c['hardware_enabled'],'contract')
check(files['v398.onnx']==m['model_sha256'] and files['v346.onnx']==m['baseline_sha256'] and all(p in files for p in m['evidence']),'identity')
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
for file,count in [('shared_audit.csv',14),('novel_audit.csv',12)]:
 rows=list(csv.DictReader(open(file)))
 check(len(rows)==32 and sum(int(r['ok']) for r in rows if r['model']=='v398')==count,file)
 for r in rows:check(files[file.split('_')[0]+'{profile}_{model}_{yaw}.csv'.format(**r)]==r['sha256'],file)
print('SIM_ONLY PASS',len(files),'files, ORT max abs',err,'motion CLOSED')

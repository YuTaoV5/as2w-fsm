import os,tempfile,shutil,csv
from pathlib import Path
import numpy as np
root=Path(__file__).resolve().parent
os.chdir(root)
import grid441 as g
orig=g.policy
tape=[]
def record(mode,o,m):
 a,n=orig(mode,o,m)
 tape.append(np.concatenate([o.flatten(),m.flatten(),a,n.flatten()]))
 return a,n
g.policy=record
with tempfile.TemporaryDirectory() as tmp:
 os.chdir(tmp)
 Path('grid441').mkdir()
 shutil.copyfile(root/'v441.onnx','v441.onnx')
 r=g.trial('v441',14,15,.85,0,1,8,0)
 os.chdir(root)
expected=next(x for x in csv.DictReader(open('all441.csv')) if [x[k] for k in ['h','yaw','v','rough','steps']]==['14','15','0.85','1','8'])
if int(expected['ok'])!=r[-1] or abs(float(expected['peak'])-r[-8])>1e-4:
 print(expected['peak'],r)
 raise ValueError('route mismatch')
a=np.array(tape,dtype='f')
if not Path('ort_smoke.npy').exists():np.save('ort_smoke.npy',a)
else:np.testing.assert_allclose(a,np.load('ort_smoke.npy'),rtol=1e-5,atol=1e-5)
print('route reproduced',len(a),'frames, ok',r[-1])

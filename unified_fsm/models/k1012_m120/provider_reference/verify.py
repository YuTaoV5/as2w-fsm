from pathlib import Path
import onnx as o,numpy as np,onnxruntime as rt,json,hashlib,copy
from onnx import numpy_helper as nh
D=Path(__file__).resolve().parent
if not __debug__: raise RuntimeError('disable Python optimization')
import tempfile
tmp=tempfile.TemporaryDirectory()
V=D/'reference/v449.onnx'
F=D/'reference/policy.onnx'
P=Path(tmp.name)/'rebuilt.onnx'
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
assert sha(V)=='1bda23a21beb179b3a28e1770e628b147499a34728cf5be2cecead9548f9f8de'
assert sha(F)=='b82585670cb6a33ea575550f4268789aaa0675b3fd0f87fcdbf6f5f404c4e017'
def session(p):
 opt=rt.SessionOptions();opt.intra_op_num_threads=1
 return rt.InferenceSession(str(p),opt,providers=['CPUExecutionProvider'])
def up(m):return m.graph.node[23].attribute[0].g.node[223].attribute[1].g
if __name__=='__main__':
 m=o.load(V);u=up(m); f=o.load(F).graph
 assert len(f.node)==295
 for a,b in zip(u.node[25:320],f.node):
  assert a.op_type==b.op_type and a.attribute==b.attribute and [x if x!='ascaled' else 'obs' for x in a.input]==list(b.input)
  assert [x if x!='araw' else 'action' for x in a.output]==list(b.output)
 w={x.name:x for x in u.initializer}
 for t in f.initializer:
  assert w[t.name].dims==t.dims
  w[t.name].CopyFrom(t)
 # Direct F160, preserving the parking network and common interface.
 nodes=list(u.node)
 scale=nh.to_array(w['ainput']).copy()
 scale.reshape(6,57)[:,6:9]=1
 w['ainput'].CopyFrom(nh.from_array(scale,'ainput'))
 nodes[21].input[0]='obs';nodes[21].output[0]='ascaled'
 for i in (321,329):nodes[i].input[0]='obs'
 nodes[336].output[0]='aout'
 keep=[nodes[21]]+nodes[25:337]
 del u.node[:];u.node.extend(keep)
 used={k for n in keep for k in n.input}
 init=[x for x in u.initializer if x.name in used]
 del u.initializer[:];u.initializer.extend(init)
 o.checker.check_model(m);o.save(m,P)
 restored=o.load(P);orig=o.load(V)
 up(restored).CopyFrom(up(orig))
 assert restored.SerializeToString()==orig.SerializeToString()
 target=D/'v454r2.onnx'
 assert sha(target)=='f4e580e7f91d2120b90413b4ac7c8f99e819cfb02bb372f9482e44a72c8571c2'
 assert o.load(target)==o.load(P)
 P=target
 native=session(F);ratio=np.array([.5,1,1]*4+[.5]*4,'f')
 old,new=session(V),session(P)
 rng=np.random.default_rng(453)
 rows={}
 for tag,ttl in [('flat',0),('down',-35),('up',40)]:
  changed=0
  for i in range(256):
   x=rng.normal(0,.05,(6,57)).astype('f');x[:,5]=-1;x[:,6]=rng.uniform(.3,.8);x[:,37:41]=.24
   x[:,3:5]=0;x[:,1]=0
   if ttl<0:x[:,4]=.4
   feed=dict(obs=x.reshape(1,-1),memory=np.array([[ttl,0,0,0]],'f'))
   a,b=old.run(None,feed);c,d=new.run(None,feed)
   assert np.isfinite(c).all() and np.array_equal(b,d)
   assert np.sign(d[0,0])==np.sign(ttl),(tag,d)
   if tag=='up':
    y=x.copy();y[:,41:]*=ratio
    ref=native.run(None,{'obs':y.reshape(1,-1)})[0]
    assert np.allclose(c*ratio,ref,atol=1e-5),np.max(abs(c*ratio-ref))
   changed+=int(not np.array_equal(a,c))
  rows[tag]=changed
 print(rows)
 assert rows==dict(flat=0,down=0,up=256)
 print('PASS',sha(P),o.__version__,rt.__version__)

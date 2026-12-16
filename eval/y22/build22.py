import onnx,numpy as np
from onnx import helper as H,numpy_helper as N
m=onnx.load('y21.onnx');g=m.graph
def c(k,a,d='f'):return N.from_array(np.asarray(a,d),k)
def op(k,a,b,**kw):return H.make_node(k,a,[b],**kw)
def wrap(key,flag):
 global g
 inner=onnx.GraphProto();inner.CopyFrom(g);del inner.input[:]
 for out in inner.output:
  for node in inner.node:
   for i,x in enumerate(node.output):
    if x==out.name:node.output[i]=key+x
  out.name=key+out.name
 sub=onnx.load(key+'/policy.onnx').graph
 del sub.input[:]
 for node in sub.node:
  for i,x in enumerate(node.input):
   if x=='obs':node.input[i]=key+'scaled'
  if node.output[0]=='action':node.output[0]=key+'raw'
 sub.initializer.extend([c(key+'input',np.tile([1]*6+[2,2,.25]+[1]*32+[.5,1,1]*4+[.5]*4,6)),c(key+'scale',[2,1,1]*4+[2]*4)])
 sub.node.insert(0,op('Mul',['obs',key+'input'],key+'scaled'))
 sub.node.extend([op('Mul',[key+'raw',key+'scale'],key+'out'),op('Identity',['memory'],key+'mem')])
 flat=onnx.load('flat.onnx').graph
 sub.initializer.extend(flat.initializer)
 sub.initializer.extend([c('frIx',np.arange(57),'int64'),c('vxIx',[6],'int64'),c('wasIx',[2],'int64'),c('keepIx',[0,1],'int64'),c('modeIx',[3],'int64'),c('stopThr',.05),c('oneVal',1.)])
 sub.node.pop()
 sub.node[-1].output[0]='driveAct'
 sub.node.append(op('Gather',['obs','frIx'],'flatInput',axis=1))
 for n in flat.node:
  if n.input[0]=='obs':n.input[0]='flatInput'
  if n.output[0]=='action':n.output[0]='parkAct'
  sub.node.append(n)
 sub.node.extend([op('Gather',['obs','vxIx'],'vxNow',axis=1),op('Gather',['memory','wasIx'],'wasMoving',axis=1),op('Greater',['vxNow','stopThr'],'goNow'),op('Where',['goNow','oneVal','wasMoving'],'armedStop'),op('Greater',['armedStop','stopThr'],'readyStop'),op('Less',['vxNow','stopThr'],'slowNow'),op('And',['readyStop','slowNow'],'parking'),op('Where',['parking','parkAct','driveAct'],key+'out'),op('Gather',['memory','keepIx'],'held',axis=1),op('Gather',['memory','modeIx'],'modeNow',axis=1),op('Concat',['held','armedStop','modeNow'],key+'mem',axis=1)])
 del sub.output[:];sub.output.extend([H.make_tensor_value_info(key+'out',1,[1,16]),H.make_tensor_value_info(key+'mem',1,[1,4])])
 nodes=[op('Gather',['memory',key+'ix'],key+'s',axis=1),op('Equal',[key+'s',key+'flag'],key+'condition'),op('Reshape',[key+'condition',key+'shape'],key+'test'),H.make_node('If',[key+'test'],['action','next_memory'],then_branch=sub,else_branch=inner)]
 g=H.make_graph(nodes,'unified'+key,list(g.input),list(g.output),[c(key+'ix',[3],'int64'),c(key+'shape',[],'int64'),c(key+'flag',flag)])
for k,s in zip('a',[-81]):wrap(k,s)
m.graph.CopyFrom(g);onnx.checker.check_model(m);from r6 import ramp
sub=ramp(.72,1.15,0,1.26,1.08,.22)
inner=onnx.GraphProto();inner.CopyFrom(g);del inner.input[:]
for n in inner.node:
 for i,x in enumerate(n.output):
  if x in ['action','next_memory']:n.output[i]='base'+x
for out in inner.output:out.name='base'+out.name
nodes=[op('Gather',['memory','ixFlag'],'sValue',axis=1),op('Equal',['sValue','rampFlag'],'rampMode'),op('Reshape',['rampMode','shapeZero'],'rampTest'),H.make_node('If',['rampTest'],['action','next_memory'],then_branch=sub,else_branch=inner)]
m.graph.CopyFrom(H.make_graph(nodes,'Y22Slope',list(g.input),list(g.output),[c('ixFlag',[3],'int64'),c('rampFlag',-145),c('shapeZero',[],'int64')]))
onnx.checker.check_model(m);onnx.save(m,'y22_kd1.onnx')

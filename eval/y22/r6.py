import onnx,numpy as np
from onnx import helper as H,numpy_helper as N
def ramp(kx,ky,atten,vy,kw,kd):
 g=onnx.load('flat.onnx').graph
 old=list(g.node);del g.node[:];del g.input[:];del g.output[:]
 def c(k,v,d='f'):g.initializer.append(N.from_array(np.array(v,d),k))
 def op(k,a,b,**kw):g.node.append(H.make_node(k,a,[b],**kw))
 c('frameIndices',np.arange(57),'int64')
 op('Gather',['obs','frameIndices'],'frame',axis=1)
 a=np.eye(57);a[3,3]=a[4,4]=atten;a[3,6]=-kx;a[4,7]=-ky;a[7,7]=vy;a[8,8]=kw+kd;a[2,8]=-4*kd
 c('slopeMap',a);op('MatMul',['frame','slopeMap'],'initial')
 c('iy',[7],'int64');c('ix',[3],'int64');c('am',6.67);c('zero',0);c('one',1);c('modifier',[0]*6+[-1,0]+[0]*49)
 op('Gather',['frame','iy'],'ycmd',axis=1);op('Abs',['ycmd'],'absY')
 op('Mul',['absY','am'],'yw');op('Clip',['yw','zero','one'],'lateral')
 op('Gather',['frame','ix'],'gradeX',axis=1)
 op('Mul',['lateral','gradeX'],'load');op('Mul',['load','modifier'],'adjX')
 op('Add',['initial','adjX'],'rampInput')
 for n in old:
  if n.input[0]=='obs':n.input[0]='rampInput'
  if n.output[0]=='action':n.output[0]='slopeAction'
  g.node.append(n)
 op('Identity',['memory'],'slopeMemory')
 g.output.extend([H.make_tensor_value_info('slopeAction',1,[1,16]),H.make_tensor_value_info('slopeMemory',1,[1,4])])
 return g
if __name__=='__main__':
 for i,p in enumerate([(.72,1.15,0,1.26,1.08,.22),(.72,1.55,0,1.3,1.08,.22)],6):
  g=ramp(*p);g.input.extend([H.make_tensor_value_info('obs',1,[1,342]),H.make_tensor_value_info('memory',1,[1,4])])
  onnx.save(H.make_model(g,opset_imports=[H.make_opsetid('',17)],ir_version=8),f'r{i}.onnx')


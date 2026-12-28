"""Low-dimensional, left/right equivariant residual for the fold after righting.
Only gravity and body rates from the controller are used as observations here.
"""
import torch as T
class Landing:
 def __init__(self,weights,like):
  self.w=T.as_tensor(weights,dtype=like.dtype,device=like.device).reshape(-1,9)
  self.offset=T.zeros_like(like)
  self.lr=like.new_tensor([[1.,-1.,1.,-1.]])
 def adjust(self,c):
  # Near a fall, move the pair above the floor independently of the supporting pair.
  w=self.w
  up=c.up
  roll=c.v[:,3]
  fast=roll.abs().clamp(max=3.)/3
  rate=(fast+.3).clamp(max=1.)
  gate=(((up+.40)*2.4).clamp(0,1)*((1.02-up)*4.5).clamp(0,1)*rate*(c.phase==0))
  bias=T.tanh(c.g[:,1:2]*3)*self.lr
  # Six symmetric / differential channels and a separate late touchdown correction.
  late=((up[:,None]-.36)*2.).clamp(0,1)
  channels=[]
  for j in range(3):
   x=w[:,j:j+1]+bias*w[:,j+3:j+4]+late*w[:,j+6:j+7]
   if j==0:x=x*self.lr
   channels.append(x)
  target=T.stack(channels,2).flatten(1)*gate[:,None]
  self.offset+=.38*(target-self.offset)
  c.nom=c.nom+self.offset

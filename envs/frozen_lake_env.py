"""Actions: 0 left, 1 forward (row+1), 2 right, 3 back (row-1)."""
import warnings
import numpy as np
MAP = ('SFFF','FHFH','FFFH','HFFG')
DELTAS = ((0,-1),(1,0),(0,1),(-1,0))
def destination(s,a):
 r,c=divmod(int(s),4);dr,dc=DELTAS[int(a)]
 return min(3,max(0,r+dr))*4+min(3,max(0,c+dc))
class FrozenLakeEnv:
 def __init__(self,mode='deterministic',seed=0,costs=None):
  if mode not in ('deterministic','stochastic','weighted'):raise ValueError(mode)
  self.mode=mode;self.rng=np.random.default_rng(seed);self.costs={int(k):float(v) for k,v in (costs or {}).items()}
  if any(k<0 or k>15 or v<0 or MAP[k//4][k%4]=='H' for k,v in self.costs.items()):raise ValueError('invalid safe-cell costs')
  self.backend=None
  for name in ('gymnasium','gym'):
   try:
    module=__import__(name);self.backend=module.make('FrozenLake-v1',desc=list(MAP),is_slippery=mode=='stochastic');break
   except ImportError:continue
  if self.backend is None:warnings.warn('gymnasium/gym absent: using NumPy FrozenLake fallback')
  self.P={s:{a:self.transitions(s,a) for a in range(4)} for s in range(16)};self.reset(seed)
 def transitions(self,s,a):
  if MAP[s//4][s%4] in 'HG':return [(1.,s,0.,True)]
  acts=((a-1)%4,a,(a+1)%4) if self.mode=='stochastic' else (a,)
  out=[]
  for b in acts:
   n=destination(s,b);tile=MAP[n//4][n%4];reward=float(tile=='G')
   if self.mode=='weighted':reward-=0.01+self.costs.get(n,0.)
   out.append((1/len(acts),n,reward,tile in 'HG'))
  return out
 def reset(self,seed=None):
  if seed is not None:self.rng=np.random.default_rng(seed)
  if self.backend is not None:
   try:result=self.backend.reset(seed=seed)
   except TypeError:result=self.backend.reset()
   self.state=int(result[0] if isinstance(result,tuple) else result)
  else:self.state=0
  self.steps=0;return self.state
 def step(self,a):
  self.steps+=1
  if self.backend is not None:
   out=self.backend.step(int(a))
   if len(out)==5:n,r,t,tr,info=out;done=t or tr
   else:n,r,done,info=out
   if self.mode=='weighted':r-=0.01+self.costs.get(int(n),0.)
  else:
   ts=self.P[self.state][int(a)];p,n,r,done=ts[int(self.rng.choice(len(ts)))];info={}
  self.state=int(n);return self.state,float(r),bool(done or self.steps>=100),info
 def close(self):
  if self.backend is not None:self.backend.close()
class BoundarySampler:
 """hold matches Gym; resample matches supplied physical demonstration."""
 def __init__(self,seed=0):self.rng=np.random.default_rng(seed);self.sync(0)
 def sync(self,state):
  self.state=int(state);r,c=divmod(self.state,4)
  self.forward_steps=3-r;self.back_steps=r;self.right_steps=3-c;self.left_steps=c
 def sample(self,intended,slippery=True,boundary='hold'):
  if boundary not in ('hold','resample'):raise ValueError(boundary)
  acts=[(intended-1)%4,intended,(intended+1)%4] if slippery else [intended]
  if boundary=='resample':acts=[a for a in acts if destination(self.state,a)!=self.state] or [intended]
  a=int(self.rng.choice(acts));n=destination(self.state,a);executed=a if n!=self.state else None
  self.sync(n);return executed,n

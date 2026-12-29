"""Actions: 0 left, 1 forward (row+1), 2 right, 3 back (row-1)."""
import warnings
import numpy as np
MAP = ('SFFF','FHFH','FFFH','HFFG')
MAP_8X8 = ('SFFFFFFF','FFFFFFFF','FFFHFFFF','FFFFFHFF',
           'FFFHFFFF','FHHFFFHF','FHFFHFHF','FFFHFFFG')
MAPS = {4: MAP, 8: MAP_8X8}
DELTAS = ((0,-1),(1,0),(0,1),(-1,0))
WEIGHTED_STEP_COST = .01
WEIGHTED_CELL_COSTS = {6: .08, 10: .08}


def weighted_entry_cost(state, costs):
 return WEIGHTED_STEP_COST + costs.get(state, 0.)


def destination(s,a,grid_size=4):
 row,col=divmod(int(s),grid_size);dr,dc=DELTAS[int(a)]
 return min(grid_size-1,max(0,row+dr))*grid_size+min(grid_size-1,max(0,col+dc))
class FrozenLakeEnv:
 def __init__(self,mode='deterministic',seed=0,costs=None,grid_size=4):
  if mode not in ('deterministic','stochastic','weighted'):raise ValueError(mode)
  if grid_size not in MAPS:raise ValueError('unsupported grid size')
  self.grid_size=grid_size;self.grid_map=MAPS[grid_size];self.tiles=''.join(self.grid_map)
  self.goal=self.tiles.index('G')
  self.mode=mode;self.rng=np.random.default_rng(seed);self.costs={int(k):float(v) for k,v in (costs or {}).items()}
  if any(k<0 or k>=len(self.tiles) or not np.isfinite(v) or v<0 or self.tiles[k]=='H' for k,v in self.costs.items()):raise ValueError('invalid safe-cell costs')
  self.backend=None
  for name in ('gymnasium','gym'):
   try:
    module=__import__(name);self.backend=module.make('FrozenLake-v1',desc=list(self.grid_map),is_slippery=mode=='stochastic');break
   except ImportError:continue
  if self.backend is None:warnings.warn('gymnasium/gym absent: using NumPy FrozenLake fallback')
  self.P={s:{a:self.transitions(s,a) for a in range(4)} for s in range(len(self.tiles))};self.reset(seed)
 def transitions(self,s,a):
  if self.tiles[s] in 'HG':return [(1.,s,0.,True)]
  acts=((a-1)%4,a,(a+1)%4) if self.mode=='stochastic' else (a,)
  out=[]
  for b in acts:
   n=destination(s,b,self.grid_size);tile=self.tiles[n];reward=float(tile=='G')
   if self.mode=='weighted':reward-=weighted_entry_cost(n,self.costs)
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
   if self.mode=='weighted':r-=weighted_entry_cost(int(n),self.costs)
  else:
   ts=self.P[self.state][int(a)];p,n,r,done=ts[int(self.rng.choice(len(ts)))];info={}
  self.state=int(n);return self.state,float(r),bool(done or self.steps>=100),info
 def close(self):
  if self.backend is not None:self.backend.close()
class BoundarySampler:
 """hold matches Gym; resample matches supplied physical demonstration."""
 def __init__(self,seed=0,grid_size=4):
  if grid_size not in MAPS:raise ValueError('unsupported grid size')
  self.grid_size=grid_size;self.rng=np.random.default_rng(seed);self.sampled_action=None;self.sync(0)
 def sync(self,state):
  if not 0<=int(state)<self.grid_size**2:raise ValueError('state outside grid')
  self.state=int(state);row,col=divmod(self.state,self.grid_size)
  self.forward_steps=self.grid_size-1-row;self.back_steps=row;self.right_steps=self.grid_size-1-col;self.left_steps=col
 def sample(self,intended,slippery=True,boundary='hold'):
  if boundary not in ('hold','resample'):raise ValueError(boundary)
  acts=[(intended-1)%4,intended,(intended+1)%4] if slippery else [intended]
  if boundary=='resample':acts=[a for a in acts if destination(self.state,a,self.grid_size)!=self.state] or [intended]
  a=int(self.rng.choice(acts));self.sampled_action=a;n=destination(self.state,a,self.grid_size);executed=a if n!=self.state else None
  self.sync(n);return executed,n

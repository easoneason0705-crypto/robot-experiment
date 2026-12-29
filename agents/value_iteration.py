import numpy as np
from .q_learning import QLearning
class ValueIteration(QLearning):
 def train(self,env,episodes=None):
  v=np.zeros(len(env.P))
  for i in range(10000):
   q=np.array([[sum(p*(r+self.gamma*v[n]*(not d)) for p,n,r,d in env.P[s][a]) for a in range(4)] for s in env.P])
   w=q.max(axis=1)
   if np.max(abs(w-v))<1e-12:break
   v=w
  self.q=q;self.iterations=i+1;return []

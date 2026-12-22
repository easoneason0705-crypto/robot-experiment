import numpy as np
class QLearning:
 algorithm='q_learning'
 def __init__(self,seed=0,gamma=.99):self.q=np.zeros((16,4));self.rng=np.random.default_rng(seed);self.gamma=gamma
 def choose_action(self,state,is_train=False,epsilon=.1):
  if is_train and self.rng.random()<epsilon:return int(self.rng.integers(4))
  return int(self.rng.choice(np.flatnonzero(self.q[state]==self.q[state].max()))) if is_train else int(self.q[state].argmax())
 def train(self,env,episodes=60000):
  history=[];visits=np.zeros_like(self.q)
  for ep in range(episodes):
   s=env.reset();epsilon=max(.05,1-ep/(episodes*.8));a=self.choose_action(s,True,epsilon);success=0
   for step in range(100):
    n,r,done,_=env.step(a);b=self.choose_action(n,True,epsilon)
    if self.algorithm=='sarsa':target=self.q[n,b]
    elif self.algorithm=='expected_sarsa':target=(1-epsilon)*self.q[n].max()+epsilon*self.q[n].mean()
    else:target=self.q[n].max()
    visits[s,a]+=1;alpha=max(.015,1/(1+visits[s,a]/100))
    self.q[s,a]+=alpha*(r+self.gamma*target*(not done)-self.q[s,a])
    s,a=n,b
    if done:success=int(n==15);break
   history.append(success)
  return history
 def save(self,path):np.save(path,self.q)
 def load(self,path):self.q=np.load(path);return self

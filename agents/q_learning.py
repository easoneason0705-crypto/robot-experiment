import numpy as np
class QLearning:
 algorithm='q_learning'
 def __init__(self,seed=0,gamma=.99):self.q=np.zeros((16,4));self.rng=np.random.default_rng(seed);self.gamma=gamma
 def choose_action(self,state,is_train=False,epsilon=.1):
  if is_train and self.rng.random()<epsilon:return int(self.rng.integers(4))
  return int(self.rng.choice(np.flatnonzero(self.q[state]==self.q[state].max()))) if is_train else int(self.q[state].argmax())
 def train(self,env,episodes=60000):
  if len(self.q)!=len(env.P):self.q=np.zeros((len(env.P),4))
  if env.grid_size==8:return self._train_batched(env,episodes)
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
    if done:success=int(n==env.goal);break
   history.append(success)
  return history
 def _train_batched(self,env,episodes):
  '''Sample parallel rollouts, averaging simultaneous TD targets per state/action.'''
  branches=len(env.P[0][0])
  transitions=np.array([[options*branches if len(options)==1 else options
                         for options in actions.values()] for actions in env.P.values()])
  destinations=transitions[:,:,:,1].astype(int)
  rewards=transitions[:,:,:,2];terminal=transitions[:,:,:,3].astype(bool)
  visits=np.zeros(self.q.size);history=np.zeros(episodes,dtype=int)
  def choose(values,epsilon):
   greedy=values==values.max(axis=1,keepdims=True)
   greedy[self.rng.random(len(values))<epsilon]=True
   return (greedy*self.rng.random(values.shape)).argmax(axis=1)
  for start in range(0,episodes,256):
   active=np.arange(start,min(start+256,episodes))
   states=np.zeros(len(active),dtype=int);epsilon=max(.05,1-start/(episodes*.8))
   actions=choose(self.q[states],epsilon)
   for step in range(100):
    sample=(states,actions,env.rng.integers(branches,size=len(active)))
    following=destinations[sample];done=terminal[sample] | (step==99)
    values=self.q[following];next_actions=choose(values,epsilon)
    if self.algorithm=='sarsa':target=values[np.arange(len(active)),next_actions]
    elif self.algorithm=='expected_sarsa':target=(1-epsilon)*values.max(1)+epsilon*values.mean(1)
    else:target=values.max(1)
    errors=rewards[sample]+self.gamma*target*~done-self.q[states,actions]
    indices=states*4+actions;counts=np.bincount(indices,minlength=self.q.size)
    visits+=counts;alpha=np.maximum(.015,1/(1+visits/100))
    self.q.ravel()[:]+=alpha*np.bincount(indices,errors,minlength=self.q.size)/np.maximum(counts,1)
    history[active[done]]=following[done]==env.goal
    active=active[~done]
    if not len(active):break
    states,actions=following[~done],next_actions[~done]
  return history.tolist()
 def save(self,path):np.save(path,self.q)
 def load(self,path):self.q=np.load(path);return self

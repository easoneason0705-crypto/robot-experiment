import sys,json,argparse
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import matplotlib
if __name__=='__main__':matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from envs.frozen_lake_env import FrozenLakeEnv
from agents.q_learning import QLearning
from agents.sarsa import SARSA
from agents.expected_sarsa import ExpectedSARSA
from agents.value_iteration import ValueIteration
CLASSES={'q_learning':QLearning,'sarsa':SARSA,'expected_sarsa':ExpectedSARSA,'value_iteration':ValueIteration}
ROOT=Path(__file__).resolve().parents[1]
def evaluate(env,agent,n=3000):
 wins=0;steps=[];returns=[]
 for ep in range(n):
  s=env.reset(seed=100000+ep);total=0
  for t in range(100):
   a=int(agent.rng.integers(4)) if agent is None else agent.choose_action(s)
   s,r,d,_=env.step(a);total+=r
   if d:break
  if s==15:wins+=1;steps.append(t+1)
  returns.append(total)
 return {'success_rate':wins/n,'mean_success_steps':float(np.mean(steps)) if steps else None,'mean_return':float(np.mean(returns)),'evaluation_episodes':n}
def main():
 parser=argparse.ArgumentParser();parser.add_argument('--episodes',type=int,default=100000);args=parser.parse_args()
 for folder in ('models','metrics','figures'):(ROOT/'artifacts'/folder).mkdir(parents=True,exist_ok=True)
 summary={'seed':42,'training_episodes':args.episodes,'gamma':.99,'step_limit':100,'weighted_costs':{6:.08,10:.08},'results':{}}
 for mode in ('deterministic','stochastic','weighted'):
  env=FrozenLakeEnv(mode,42,costs={6:.08,10:.08});result={};fig,ax=plt.subplots()
  vi=ValueIteration(42);vi.train(env);opt=evaluate(env,vi)
  for name,cls in CLASSES.items():
   agent=cls(42);history=agent.train(env,args.episodes);agent.save(ROOT/'artifacts/models'/f'{mode}_{name}.npy')
   metrics=evaluate(env,agent);metrics['success_gap_to_vi']=opt['success_rate']-metrics['success_rate'];metrics['return_gap_to_vi']=opt['mean_return']-metrics['mean_return']
   # First rolling training block reaching 90% of optimal evaluation success; exploration means it may never occur.
   rolling=np.convolve(history,np.ones(1000)/1000,'valid') if history else np.array([])
   hits=np.flatnonzero(rolling>=.9*opt['success_rate']);metrics['convergence_episode']=int(hits[0]+1000) if len(hits) else None
   result[name]=metrics
   if len(rolling):ax.plot(np.arange(len(rolling))[::100]+1000,rolling[::100],label=name)
   f,axes=plt.subplots(1,2,figsize=(9,4));im=axes[0].imshow(agent.q.max(1).reshape(4,4));f.colorbar(im,ax=axes[0]);axes[0].set_title('Value')
   axes[1].imshow(np.zeros((4,4)),cmap='Blues');axes[1].set_title('Policy (H/G terminal)')
   from envs.frozen_lake_env import MAP
   for s in range(16):axes[1].text(s%4,s//4,MAP[s//4][s%4] if MAP[s//4][s%4] in 'HG' else ('←','↓','→','↑')[agent.choose_action(s)],ha='center')
   f.tight_layout();f.savefig(ROOT/'artifacts/figures'/f'{mode}_{name}_policy.png',dpi=200);plt.close(f)
  random=QLearning(42);random.choose_action=lambda s:int(random.rng.integers(4));result['random']=evaluate(env,random)
  ax.set(title=mode,xlabel='Training episode',ylabel='Rolling training success');ax.legend();fig.savefig(ROOT/'artifacts/figures'/f'{mode}_learning.png',dpi=200);plt.close(fig)
  f,ax=plt.subplots(figsize=(9,4));ax.bar(list(result),[v['success_rate'] for v in result.values()]);ax.set(ylim=(0,1),ylabel='Evaluation success',title=mode);f.tight_layout();f.savefig(ROOT/'artifacts/figures'/f'{mode}_success.png',dpi=200);plt.close(f)
  summary['results'][mode]=result;env.close();print(mode,json.dumps(result),flush=True)
 (ROOT/'artifacts/metrics/summary.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')
if __name__=='__main__':main()

import sys,argparse,json
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
def main():
 p=argparse.ArgumentParser();p.add_argument('--backend',choices=['mock','real'],default='mock');p.add_argument('--mode',choices=['deterministic','stochastic'],default='deterministic');p.add_argument('--algo',choices=['q_learning','sarsa','expected_sarsa','value_iteration'],default='q_learning');p.add_argument('--headless',action='store_true');p.add_argument('--save-gif');p.add_argument('--port',default='COM5');p.add_argument('--step-cm',type=int,default=50);p.add_argument('--settle-sec',type=float,default=3);p.add_argument('--speed-cms','--speed',dest='speed_cms',type=int,default=30);p.add_argument('--takeoff-cm',type=int,default=80);p.add_argument('--tag-map');p.add_argument('--seed',type=int,default=42);p.add_argument('--boundary',choices=['hold','resample'],default='hold');a=p.parse_args()
 if a.headless:
  import matplotlib;matplotlib.use('Agg')
 from scripts.train import CLASSES,ROOT
 from envs.frozen_lake_env import BoundarySampler,MAP
 from drone.controller import MockDroneController,SerialDroneController
 from viz.realtime_viz import RealtimeViz
 agent=CLASSES[a.algo]().load(ROOT/'artifacts/models'/f'{a.mode}_{a.algo}.npy')
 c=MockDroneController() if a.backend=='mock' else SerialDroneController(port=a.port,step_cm=a.step_cm,settle_sec=a.settle_sec,speed_cms=a.speed_cms,takeoff_cm=a.takeoff_cm,tag_map=json.loads(Path(a.tag_map).read_text()) if a.tag_map else {})
 sampler=BoundarySampler(a.seed);viz=RealtimeViz(a.headless);path=[0]
 try:
  c.connect();c.takeoff();viz.update(path)
  for i in range(100):
   s,_=c.get_position();sampler.sync(s);intended=agent.choose_action(s);actual,_=sampler.sample(intended,a.mode=='stochastic',a.boundary)
   c.move_grid(actual);s,source=c.get_position();path.append(s);tile=MAP[s//4][s%4];viz.update(path,intended,actual,source,'goal' if tile=='G' else 'hole' if tile=='H' else 'flying')
   if tile in 'HG':break
 except KeyboardInterrupt:print('Interrupted; landing')
 finally:
  try:c.land()
  finally:c.shutdown()
  viz.save(a.save_gif or ROOT/'artifacts/figures'/f'demo_{a.mode}.png')
 print('Final state:',path[-1],'steps:',len(path)-1)
if __name__=='__main__':main()

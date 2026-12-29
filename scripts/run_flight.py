import sys,argparse,json
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
def main():
 from envs.frozen_lake_env import BoundarySampler,MAPS
 p=argparse.ArgumentParser();p.add_argument('--backend',choices=['mock','real'],default='mock');p.add_argument('--mode',choices=['deterministic','stochastic','weighted'],default='deterministic');p.add_argument('--algo',choices=['q_learning','sarsa','expected_sarsa','value_iteration'],default='q_learning');p.add_argument('--headless',action='store_true');p.add_argument('--save-gif');p.add_argument('--port',default='COM5');p.add_argument('--step-cm',type=int,default=50);p.add_argument('--settle-sec',type=float,default=3);p.add_argument('--speed-cms','--speed',dest='speed_cms',type=int,default=30);p.add_argument('--takeoff-cm',type=int,default=80);p.add_argument('--tag-map');p.add_argument('--seed',type=int,default=42);p.add_argument('--boundary',choices=['hold','resample'],default='hold')
 p.add_argument('--map-size',type=int,choices=MAPS,default=4)
 p.add_argument('--step-x-cm',type=int,help='Left/right distance; defaults to --step-cm')
 p.add_argument('--step-y-cm',type=int,help='Forward/back distance; defaults to --step-cm')
 p.add_argument('--yaw-correct',action='store_true',help='Correct heading after each real move')
 p.add_argument('--yaw-threshold',type=float,default=5.0,help='Minimum heading error in degrees (default: 5)')
 p.add_argument('--yaw-sign',type=int,choices=[-1,1],default=1,help='Rotation sign (default: 1)')
 a=p.parse_args()
 if a.headless:
  import matplotlib;matplotlib.use('Agg')
 from scripts.train import CLASSES,ROOT,artifact_prefix
 from drone.controller import MockDroneController,SerialDroneController
 from viz.realtime_viz import ACTION_LABELS,RealtimeViz
 size=a.map_size;grid_map=MAPS[size];prefix=artifact_prefix(size)
 agent=CLASSES[a.algo]().load(ROOT/'artifacts/models'/f'{prefix}{a.mode}_{a.algo}.npy')
 if agent.q.shape!=(size**2,4):p.error('model shape does not match map size')
 c=MockDroneController(grid_size=size) if a.backend=='mock' else SerialDroneController(
  grid_size=size,port=a.port,step_cm=a.step_cm,settle_sec=a.settle_sec,speed_cms=a.speed_cms,
  takeoff_cm=a.takeoff_cm,tag_map=json.loads(Path(a.tag_map).read_text()) if a.tag_map else {},
  step_x_cm=a.step_x_cm,step_y_cm=a.step_y_cm,yaw_correct=a.yaw_correct,
  yaw_threshold_deg=a.yaw_threshold,yaw_sign=a.yaw_sign)
 sampler=BoundarySampler(a.seed,grid_size=size);viz=RealtimeViz(a.headless,grid_size=size,grid_map=grid_map)
 s=0;path=[s];tag_hits=0
 status_for={'G':'goal','H':'hole'}
 try:
  c.connect();c.takeoff()
  s,source=c.get_position();path[0]=s
  row,col=divmod(s,size);status=status_for.get(grid_map[row][col],'flying')
  viz.update(path,source=source,status=status)
  for step in range(1,101):
   if status!='flying':break
   sampler.sync(s)
   intended=agent.choose_action(s);actual,_=sampler.sample(intended,a.mode=='stochastic',a.boundary)
   slipped=sampler.sampled_action!=intended
   c.move_grid(actual)
   s,source=c.get_position();path.append(s);tag_hits+=source=='AprilTag'
   row,col=divmod(s,size);status=status_for.get(grid_map[row][col],'flying')
   print(f'Step {step:03d} | Intended: {ACTION_LABELS[intended][0]} -> Actual: {ACTION_LABELS[actual][0]}'
         f'{" [SLIP]" if slipped else ""} | Pos: ({row},{col}) [{s}] | Source: {source} | Status: {status.upper()}',flush=True)
   viz.update(path,intended,actual,source,status,slipped=slipped)
 except KeyboardInterrupt:print('Interrupted; landing')
 finally:
  try:c.land()
  finally:c.shutdown()
  if viz.frames:viz.save(a.save_gif or ROOT/'artifacts/figures'/f'{prefix}demo_{a.mode}.png')
 steps=len(path)-1
 print('Final state:',path[-1],'steps:',steps)
 print(f'AprilTag hits: {tag_hits}/{steps} ({tag_hits/steps if steps else 0:.1%})')
if __name__=='__main__':main()

from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from PIL import Image
from envs.frozen_lake_env import MAP
class RealtimeViz:
 def __init__(self,headless=False):
  self.fig,self.ax=plt.subplots(figsize=(7,7));self.frames=[];self.headless=headless
 def update(self,path,intended=None,actual=None,source='Trajectory',status='flying'):
  ax=self.ax;ax.clear();colors={'S':'lightblue','F':'aliceblue','H':'dimgray','G':'lightgreen'}
  for s in range(16):
   r,c=divmod(s,4);tile=MAP[r][c];ax.add_patch(Rectangle((c,r),1,1,facecolor=colors[tile],edgecolor='gray'));ax.text(c+.5,r+.5,tile,ha='center')
  for x,y in zip(path,path[1:]):
   r,c=divmod(x,4);rr,cc=divmod(y,4);ax.annotate('',(cc+.5,rr+.5),(c+.5,r+.5),arrowprops={'arrowstyle':'->','color':'red','alpha':.5})
  r,c=divmod(path[-1],4);ax.scatter(c+.5,r+.5,s=250,c='orange',edgecolors='black')
  ax.set(xlim=(0,4),ylim=(4,0),aspect='equal',title=f'Step {len(path)-1} | intended={intended} actual={actual}\n{source} | {status}')
  self.fig.canvas.draw();self.frames.append(Image.fromarray(np.asarray(self.fig.canvas.buffer_rgba()).copy()).convert('RGB'))
  if not self.headless:plt.pause(.1)
 def save(self,path):
  path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
  if path.suffix=='.gif':self.frames[0].save(path,save_all=True,append_images=self.frames[1:],duration=300,loop=0)
  self.fig.savefig(path.with_suffix('.png'),dpi=180);plt.close(self.fig)

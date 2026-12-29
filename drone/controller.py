from abc import ABC,abstractmethod
from math import isfinite
import time
from envs.frozen_lake_env import MAPS,destination
class BaseDroneController(ABC):
 @abstractmethod
 def connect(self):pass
 @abstractmethod
 def takeoff(self):pass
 @abstractmethod
 def move_grid(self,action):pass
 @abstractmethod
 def get_position(self):pass
 @abstractmethod
 def land(self):pass
 @abstractmethod
 def shutdown(self):pass
class MockDroneController(BaseDroneController):
 def __init__(self,grid_size=4,**kwargs):
  if grid_size not in MAPS:raise ValueError('unsupported grid size')
  self.grid_size=grid_size;self.state=0;self.source='Trajectory';self.airborne=False
 def connect(self):return self
 def takeoff(self):self.airborne=True
 def move_grid(self,action):
  if action is not None:self.state=destination(self.state,action,self.grid_size)
 def get_position(self):return self.state,self.source
 def land(self):self.airborne=False
 def shutdown(self):self.airborne=False
class SerialDroneController(MockDroneController):
 VISION_POLL_INTERVAL=.08
 VISION_POLLS=7
 VISION_CONFIRM_FRAMES=3

 def __init__(self,port='COM5',step_cm=50,settle_sec=3,speed_cms=30,takeoff_cm=80,tag_map=None,speed=None,grid_size=4,
              *,step_x_cm:int|None=None,step_y_cm:int|None=None,yaw_correct:bool=False,
              yaw_threshold_deg:float=5.0,yaw_sign:int=1,**kwargs):
  super().__init__(grid_size);self.port=port;self.step_cm=step_cm;self.settle_sec=settle_sec;self.speed=speed_cms if speed is None else speed;self.takeoff_cm=takeoff_cm;self.tag_map={int(k):int(v) for k,v in (tag_map or {}).items()};self.st=None;self.last_vision=None
  self.step_x_cm=step_cm if step_x_cm is None else step_x_cm
  self.step_y_cm=step_cm if step_y_cm is None else step_y_cm
  self.yaw_correct=yaw_correct;self.yaw_threshold_deg=yaw_threshold_deg;self.yaw_sign=yaw_sign;self.initial_yaw=None
  if (not all(1<=distance<=32767 for distance in (step_cm,self.step_x_cm,self.step_y_cm,takeoff_cm))
      or settle_sec<1 or not 1<=self.speed<=30 or any(not 0<=v<grid_size**2 for v in self.tag_map.values())):
   raise ValueError('invalid flight configuration')
  if not 0<=yaw_threshold_deg<=180 or yaw_sign not in (-1,1):raise ValueError('invalid yaw configuration')
 def connect(self):
  from sdk.SerialThread import SerialThread
  self.st=SerialThread(self.port);return self
 def takeoff(self):
  self.st.send().vision_mode(3);time.sleep(.5);self.st.send().speed(self.speed);time.sleep(.5)
  self.airborne=True;self.st.send().takeoff(self.takeoff_cm);time.sleep(max(5,self.settle_sec))
  self.initial_yaw=self._read_yaw()
 def move_grid(self,action):
  moved=action is not None and destination(self.state,action,self.grid_size)!=self.state
  if moved:
   distance=self.step_x_cm if action in (0,2) else self.step_y_cm
   getattr(self.st.send(),('left','forward','right','back')[action])(distance)
   super().move_grid(action)
  time.sleep(self.settle_sec)
  if moved and self.yaw_correct and self.initial_yaw is not None:self._correct_yaw()
 def _read_yaw(self):
  base=self.st.thead_local_read.rdp.get_fh0c_base()
  if base is not None and isfinite(base.imu[2]):return base.imu[2]
  return None
 def _correct_yaw(self):
  yaw=self._read_yaw()
  if yaw is None:return
  error=(yaw-self.initial_yaw+180.0)%360.0-180.0
  if abs(error)<self.yaw_threshold_deg:return
  degrees=max(-25,min(25,int(round(-self.yaw_sign*error))))
  if degrees:
   self.st.send().rotate(degrees)
   print(f'[YawCorrect] err={error:+.1f}° -> rotate({degrees:+d}°)',flush=True)
   time.sleep(.8)
 def get_position(self):
  self.source='Trajectory'
  if not self.st or not self.tag_map:return self.state,self.source
  parser=self.st.thead_local_read.rdp
  row,col=divmod(self.state,self.grid_size)
  candidate_tag=None;consecutive=0
  for poll in range(self.VISION_POLLS):
   if poll:time.sleep(self.VISION_POLL_INTERVAL)
   vision=parser.get_vision()
   if vision is self.last_vision:continue
   self.last_vision=vision
   tag=vision.tag_id if vision is not None and vision.flag & 0x10 else None
   state=self.tag_map.get(tag)
   if state is not None:
    tag_row,tag_col=divmod(state,self.grid_size)
    distance=abs(row-tag_row)+abs(col-tag_col)
    if distance<=1:
     self.state=state;self.source='AprilTag';break
    if distance==2:
     consecutive=consecutive+1 if tag==candidate_tag else 1
     candidate_tag=tag
     if consecutive>=self.VISION_CONFIRM_FRAMES:
      self.state=state;self.source='AprilTag';break
     continue
   candidate_tag=None;consecutive=0
  return self.state,self.source
 def land(self):
  if self.st and self.airborne:self.st.send().land();time.sleep(self.settle_sec)
  self.airborne=False
 def shutdown(self):
  if self.st:self.st.shutdown();self.st=None

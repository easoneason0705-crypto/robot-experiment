from abc import ABC,abstractmethod
import inspect,time
from envs.frozen_lake_env import BoundarySampler,destination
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
 def __init__(self,**kwargs):self.state=0;self.source='Trajectory';self.airborne=False
 def connect(self):return self
 def takeoff(self):self.airborne=True
 def move_grid(self,action):
  if action is not None:self.state=destination(self.state,action)
 def get_position(self):return self.state,self.source
 def land(self):self.airborne=False
 def shutdown(self):self.airborne=False
class SerialDroneController(MockDroneController):
 def __init__(self,port='COM5',step_cm=30,settle_sec=3,speed=20,tag_map=None,**kwargs):
  super().__init__();self.port=port;self.step_cm=step_cm;self.settle_sec=settle_sec;self.speed=speed;self.tag_map={int(k):int(v) for k,v in (tag_map or {}).items()};self.st=None;self.last_vision=None
  if step_cm<=0 or settle_sec<1 or not 1<=speed<=30 or any(not 0<=v<16 for v in self.tag_map.values()):raise ValueError('invalid flight configuration')
 def connect(self):
  from sdk.CommandConstructor import CommandConstructor
  for name in ('forward','back','left','right','speed'):
   if '# TODO impl it' in inspect.getsource(getattr(CommandConstructor,name)):raise RuntimeError('SDK '+name+' is an unimplemented stub; real flight blocked before opening port')
  from sdk.SerialThread import SerialThread
  self.st=SerialThread(self.port);return self
 def takeoff(self):
  self.st.send().vision_mode(3);time.sleep(.5);self.st.send().speed(self.speed);time.sleep(.5)
  self.airborne=True;self.st.send().takeoff(50);time.sleep(self.settle_sec)
 def move_grid(self,action):
  if action is not None and destination(self.state,action)!=self.state:
   getattr(self.st.send(),('left','forward','right','back')[action])(self.step_cm)
   super().move_grid(action)
  time.sleep(self.settle_sec);self.get_position()
 def get_position(self):
  vision=self.st.thead_local_read.rdp.get_vision() if self.st else None
  # A cached object is not a fresh localization observation.
  if vision is not None and vision is not self.last_vision and vision.flag & 0x10 and vision.tag_id in self.tag_map:
   self.state=self.tag_map[vision.tag_id];self.source='AprilTag'
  else:self.source='Trajectory'
  self.last_vision=vision;return self.state,self.source
 def land(self):
  if self.st and self.airborne:self.st.send().land();time.sleep(self.settle_sec)
  self.airborne=False
 def shutdown(self):
  if self.st:self.st.shutdown();self.st=None

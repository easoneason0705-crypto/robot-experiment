from abc import ABC,abstractmethod
from math import isfinite
import time
import numpy as np
from envs.frozen_lake_env import MAPS,destination


class FlightAbort(RuntimeError):
 """A flight interlock blocked takeoff or requested a landing."""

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
 TELEMETRY_MAX_AGE=5.0
 TELEMETRY_GRACE_SEC=1.0
 PREFLIGHT_TELEMETRY_WAIT_SEC=3.0
 CONTROL_POLL_INTERVAL=.1
 ARRIVE_CONFIRM_FRAMES=3
 ARRIVE_MAX_MOVES=4
 ARRIVE_MIN_MOVE_CM=10
 ARRIVE_HORIZONTAL_MARGIN_CM=10
 ARRIVE_SETTLE_MARGIN_SEC=.4

 def __init__(self,port='COM5',step_cm=50,settle_sec=3,speed_cms=30,takeoff_cm=80,tag_map=None,speed=None,grid_size=4,
              *,step_x_cm:int|None=None,step_y_cm:int|None=None,yaw_correct:bool=False,
              yaw_threshold_deg:float=5.0,yaw_sign:int=1,control_mode='relative',
              calibration=None,arrive_tolerance_cm=8.0,arrive_timeout_sec=12.0,
              min_battery_v=None,serial_factory=None,**kwargs):
  super().__init__(grid_size);self.port=port;self.step_cm=step_cm;self.settle_sec=settle_sec;self.speed=speed_cms if speed is None else speed;self.takeoff_cm=takeoff_cm;self.tag_map={int(k):int(v) for k,v in (tag_map or {}).items()};self.st=None;self.last_vision=None
  self.step_x_cm=step_cm if step_x_cm is None else step_x_cm
  self.step_y_cm=step_cm if step_y_cm is None else step_y_cm
  self.yaw_correct=yaw_correct;self.yaw_threshold_deg=yaw_threshold_deg;self.yaw_sign=yaw_sign;self.initial_yaw=None
  if (not all(1<=distance<=32767 for distance in (step_cm,self.step_x_cm,self.step_y_cm,takeoff_cm))
      or not isfinite(settle_sec) or settle_sec<1 or not 1<=self.speed<=30
      or any(not 0<=v<grid_size**2 for v in self.tag_map.values())):
   raise ValueError('invalid flight configuration')
  if not 0<=yaw_threshold_deg<=180 or yaw_sign not in (-1,1):raise ValueError('invalid yaw configuration')
  if control_mode not in ('relative','arrive'):
   raise ValueError('invalid control mode')
  if min_battery_v is not None and (not isfinite(min_battery_v) or min_battery_v<=0):
   raise ValueError('minimum battery voltage must be positive')
  self.control_mode=control_mode
  self.calibration=calibration
  self.arrive_tolerance_cm=arrive_tolerance_cm
  self.arrive_timeout_sec=arrive_timeout_sec
  self.min_battery_v=min_battery_v
  self.serial_factory=serial_factory
  self.abort_reason=None
  self.targets={}
  if control_mode=='arrive':
   self._configure_arrive()

 def _configure_arrive(self):
  if self.calibration is None or self.min_battery_v is None:
   raise ValueError('arrive control requires location calibration and minimum battery voltage')
  tolerance=self.arrive_tolerance_cm
  if (not 1<=tolerance<min(self.step_x_cm,self.step_y_cm)/2
      or not isfinite(self.arrive_timeout_sec) or self.arrive_timeout_sec<=0):
   raise ValueError('invalid arrival tolerance or timeout')
  if self.calibration.max_error_cm>tolerance/2:
   raise ValueError('calibration residual exceeds half the arrival tolerance')
  if self.calibration.rotation[2,2]<np.cos(np.deg2rad(5)):
   raise ValueError('calibrated flight plane is tilted or local +Z does not point up')
  self.altitude_margin_cm=max(15,2*tolerance)
  if self.takeoff_cm<=self.altitude_margin_cm:
   raise ValueError('takeoff height must exceed the permitted altitude deviation')
  self.flight_bounds=(
   (-self.step_x_cm/2,(self.grid_size-.5)*self.step_x_cm),
   (-self.step_y_cm/2,(self.grid_size-.5)*self.step_y_cm),
   (self.takeoff_cm-self.altitude_margin_cm,self.takeoff_cm+self.altitude_margin_cm),
  )
  for state in range(self.grid_size**2):
   row,col=divmod(state,self.grid_size)
   target=self.calibration.to_global((col*self.step_x_cm,row*self.step_y_cm,self.takeoff_cm))
   command=tuple(int(round(value)) for value in target)
   if any(not -32768<=value<=32767 for value in command):
    raise ValueError(f'global target for state {state} exceeds signed int16 range')
   self.targets[state]=command

 def connect(self):
  from sdk.SerialThread import SerialThread
  self.st=SerialThread(self.port,serial_factory=self.serial_factory);return self

 def _abort(self,reason):
  self.abort_reason=reason
  print(f'FLIGHT ABORT: {reason}',flush=True)
  if self.airborne:
   self.land()
  raise FlightAbort(reason)

 def _checked_frame(self,*,preflight=False,arrival_deadline=None,after=None,check_bounds=False):
  parser=self.st.thead_local_read.rdp
  telemetry_deadline=None
  while True:
   frame=parser.get_fh0c_base()
   now=time.monotonic()
   age=None if frame is None else now-frame.received_at
   # Check the latest sample before timing out the wait for telemetry.
   if (age is not None and 0<=age<=self.TELEMETRY_MAX_AGE
       and (arrival_deadline is None or now<arrival_deadline)):
    if not isfinite(frame.vol) or frame.vol<=0:
     self._abort('invalid battery telemetry')
    if frame.vol<=self.min_battery_v:
     self._abort(f'low battery {frame.vol:.1f} V (limit {self.min_battery_v:g} V)')
    if check_bounds:
     self._check_bounds(frame)
    if after is None or frame.received_at>after:
     return frame
   if telemetry_deadline is None:
    if preflight:
     telemetry_deadline=now+self.PREFLIGHT_TELEMETRY_WAIT_SEC
    elif age is not None and age>=0:
     # Measure the outage from the last packet, even after a delayed control tick.
     telemetry_deadline=frame.received_at+self.TELEMETRY_MAX_AGE+self.TELEMETRY_GRACE_SEC
    else:
     telemetry_deadline=now+self.TELEMETRY_GRACE_SEC
   if arrival_deadline is not None and arrival_deadline<telemetry_deadline:
    if now>=arrival_deadline:
     return None
    deadline=arrival_deadline
   else:
    deadline=telemetry_deadline
   if now>=deadline:
    self._abort('missing or stale base telemetry')
   time.sleep(min(deadline-now,self.CONTROL_POLL_INTERVAL))

 def _check_bounds(self,frame,taking_off=False):
  try:
   x,y,z=self.calibration.to_local(frame.loc)
  except ValueError:
   self._abort('invalid global position telemetry')
  (lower_x,upper_x),(lower_y,upper_y),(lower_z,upper_z)=self.flight_bounds
  if taking_off:
   lower_z=-self.arrive_tolerance_cm
  if (not lower_x<=x<=upper_x or not lower_y<=y<=upper_y or not lower_z<=z<=upper_z):
   self._abort(f'out of bounds at local ({x:.1f}, {y:.1f}, {z:.1f}) cm')

 def _hold(self,seconds,*,taking_off=False,arrival_deadline=None):
  if self.min_battery_v is None:
   time.sleep(seconds)
   return
  deadline=time.monotonic()+seconds
  if arrival_deadline is not None:
   deadline=min(deadline,arrival_deadline)
  while True:
   frame=self._checked_frame(arrival_deadline=arrival_deadline)
   if frame is None:
    return
   if self.control_mode=='arrive':
    self._check_bounds(frame,taking_off)
   remaining=deadline-time.monotonic()
   if remaining<=0:
    return
   time.sleep(min(remaining,self.CONTROL_POLL_INTERVAL))

 def _arrive_move(self,local,target_local):
  errors=np.subtract(target_local,local)
  directions=(('left','right'),('back','forward'),('down','up'))
  limits=(self.step_x_cm+self.ARRIVE_HORIZONTAL_MARGIN_CM,
          self.step_y_cm+self.ARRIVE_HORIZONTAL_MARGIN_CM,self.altitude_margin_cm)
  for axis in sorted(range(3),key=lambda axis: abs(errors[axis]),reverse=True):
   delta=errors[axis]
   lower,upper=self.flight_bounds[axis]
   clearance=upper-local[axis] if delta>0 else local[axis]-lower
   distance=min(max(self.ARRIVE_MIN_MOVE_CM,round(abs(delta))),
                int(clearance),int(limits[axis]),32767)
   # A minimum-sized pulse should still reduce the measured axis error.
   if self.ARRIVE_MIN_MOVE_CM<=distance<2*abs(delta):
    negative,positive=directions[axis]
    return (positive if delta>0 else negative),distance
  return None

 def _move_to_waypoint(self,state):
  row,col=divmod(state,self.grid_size)
  target_local=(col*self.step_x_cm,row*self.step_y_cm,self.takeoff_cm)
  target=self.targets[state]
  started=time.monotonic()
  deadline=started+self.arrive_timeout_sec
  checked_start=False
  confirmed=moves=0
  after=started
  while True:
   frame=self._checked_frame(arrival_deadline=deadline,after=after,check_bounds=True)
   if frame is None:
    break
   if not checked_start:
    if np.linalg.norm(np.subtract(frame.loc,self.targets[self.state]))>self.arrive_tolerance_cm:
     self._abort('position has drifted from the last confirmed waypoint')
    checked_start=True
   error=float(np.linalg.norm(np.subtract(frame.loc,target)))
   print(f'[Arrive] loc {frame.loc} cm | target {target} cm | error {error:.1f} cm',flush=True)
   after=frame.received_at
   if error<=self.arrive_tolerance_cm:
    confirmed+=1
    if confirmed>=self.ARRIVE_CONFIRM_FRAMES:
     self.state=state
     print(f'Arrived at global {target} cm | error {error:.1f} cm',flush=True)
     return
   else:
    confirmed=0
    if moves>=self.ARRIVE_MAX_MOVES:
     self._abort(f'arrival did not converge after {moves} moves at state {state}, target {target} cm')
    correction=self._arrive_move(self.calibration.to_local(frame.loc),target_local) if state!=self.state else None
    if correction is not None and time.monotonic()<deadline:
     direction,distance=correction
     moves+=1
     print(f'[Arrive] move {moves}/{self.ARRIVE_MAX_MOVES}: {direction}({distance} cm)',flush=True)
     getattr(self.st.send(),direction)(distance)
     self._hold(distance/self.speed+self.ARRIVE_SETTLE_MARGIN_SEC,arrival_deadline=deadline)
     after=time.monotonic()
  self._abort(f'arrival timeout at state {state}, target {target} cm')

 def _wait_for_arrival(self,state,after,*,taking_off=False):
  target=self.targets[state]
  deadline=time.monotonic()+self.arrive_timeout_sec
  previous=None
  confirmed=0
  while time.monotonic()<deadline:
   frame=self._checked_frame(arrival_deadline=deadline)
   if frame is None:
    break
   self._check_bounds(frame,taking_off)
   if frame is not previous and frame.received_at>after:
    previous=frame
    error=float(np.linalg.norm(np.subtract(frame.loc,target)))
    confirmed=confirmed+1 if error<=self.arrive_tolerance_cm else 0
    if confirmed>=self.ARRIVE_CONFIRM_FRAMES:
     self.state=state
     print(f'Arrived at global {target} cm | error {error:.1f} cm',flush=True)
     return
   time.sleep(max(0,min(deadline-time.monotonic(),self.CONTROL_POLL_INTERVAL)))
  self._abort(f'arrival timeout at state {state}, target {target} cm')

 def takeoff(self):
  self.st.send().vision_mode(3);time.sleep(.5);self.st.send().speed(self.speed);time.sleep(.5)
  if self.min_battery_v is not None:
   frame=self._checked_frame(preflight=True)
   print(f'Preflight battery: {frame.vol:.1f} V',flush=True)
   if self.control_mode=='arrive':
    self._check_bounds(frame,taking_off=True)
    if np.linalg.norm(self.calibration.to_local(frame.loc))>self.arrive_tolerance_cm:
     self._abort('preflight position does not match the calibrated ground start')
  self.initial_yaw=self._read_yaw()
  self.airborne=True;self.st.send().takeoff(self.takeoff_cm)
  self._hold(max(5,self.settle_sec),taking_off=True)
  if self.control_mode=='arrive':
   self._wait_for_arrival(0,time.monotonic(),taking_off=True)
  if self.initial_yaw is None:
   self.initial_yaw=self._read_yaw()
  if self.yaw_correct and self.initial_yaw is not None:
   self._correct_yaw()

 def move_grid(self,action):
  if self.control_mode=='arrive':
   if not self.airborne:
    self._abort('arrive movement requires a completed takeoff')
   target=self.state if action is None else destination(self.state,action,self.grid_size)
   moved=target!=self.state
   self._move_to_waypoint(target)
   if moved and self.yaw_correct and self.initial_yaw is not None:
    self._correct_yaw()
   return
  if self.min_battery_v is not None:
   self._checked_frame()
  moved=action is not None and destination(self.state,action,self.grid_size)!=self.state
  if moved:
   distance=self.step_x_cm if action in (0,2) else self.step_y_cm
   getattr(self.st.send(),('left','forward','right','back')[action])(distance)
   super().move_grid(action)
  self._hold(self.settle_sec)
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
   self._hold(.8)
 def get_position(self):
  if self.min_battery_v is not None and self.airborne:
   frame=self._checked_frame()
   if self.control_mode=='arrive':
    self._check_bounds(frame)
    return self.state,'Global XYZ'
  self.source='Trajectory'
  if not self.st or not self.tag_map:return self.state,self.source
  parser=self.st.thead_local_read.rdp
  row,col=divmod(self.state,self.grid_size)
  candidate_tag=None;consecutive=0
  for poll in range(self.VISION_POLLS):
   if poll:self._hold(self.VISION_POLL_INTERVAL)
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

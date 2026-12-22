import unittest
from queue import Queue
from types import SimpleNamespace
from sdk.CommandConstructor import CommandConstructor
from envs.frozen_lake_env import BoundarySampler,destination,FrozenLakeEnv
from drone.controller import SerialDroneController
class CoreTests(unittest.TestCase):
 def test_vision(self):
  q=Queue();c=CommandConstructor(q)
  for mode in (2,3):
   c.vision_mode(mode);_,packet=q.get();self.assertEqual(packet[3:5],bytes([0,14]));self.assertEqual(packet[6],mode);self.assertEqual(packet[3:16],packet[16:29]);self.assertEqual(sum(packet[:-1])&255,packet[-1])
  with self.assertRaises(ValueError):c.vision_mode(1)
 def test_boundaries(self):
  b=BoundarySampler(1)
  for policy in ('hold','resample'):
   for s in range(16):
    for intended in range(4):
     for _ in range(30):
      b.sync(s);actual,n=b.sample(intended,True,policy);self.assertTrue(0<=n<16)
      self.assertEqual(n,s if actual is None else destination(s,actual));self.assertEqual(b.forward_steps+b.back_steps,3);self.assertEqual(b.left_steps+b.right_steps,3)
 def test_localization(self):
  c=SerialDroneController(tag_map={7:10});v=SimpleNamespace(flag=16,tag_id=7)
  c.st=SimpleNamespace(thead_local_read=SimpleNamespace(rdp=SimpleNamespace(get_vision=lambda:v)))
  self.assertEqual(c.get_position(),(10,'AprilTag'));self.assertEqual(c.get_position(),(10,'Trajectory'))
  c.state=11;v=SimpleNamespace(flag=0,tag_id=7);self.assertEqual(c.get_position(),(11,'Trajectory'))
  v=SimpleNamespace(flag=16,tag_id=99);self.assertEqual(c.get_position(),(11,'Trajectory'))
 def test_real_guard(self):
  with self.assertRaises(RuntimeError):SerialDroneController().connect()
 def test_transition_model(self):
  for mode in ('deterministic','stochastic','weighted'):
   e=FrozenLakeEnv(mode)
   for s in range(16):
    for a in range(4):self.assertAlmostEqual(sum(t[0] for t in e.P[s][a]),1)
   e.close()
if __name__=='__main__':unittest.main()

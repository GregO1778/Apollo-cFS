import copy,unittest,sys
from pathlib import Path

from c1_cfs_powered import CfsLmComputer
from unittest.mock import patch
class RegisterTests(unittest.TestCase):
 def test_register_width_and_snapshot_immutability(self):
  from types import SimpleNamespace
  for target in ('CM','LM'):
   for raw in (0,32767,32768,60482,65535,4294962242,-5054):
    registers={k:raw for k in ('a','l','q','eb','fb','pc')}
    packet=dict(state=dict(registers,cdu=[1,2,3],relays=[0]*16),cycles=0,paused=True,fault=False)
    bridge=SimpleNamespace(states={target:packet})
    before=copy.deepcopy(packet)
    with patch('c1_cfs_powered.check_barrier'):c=CfsLmComputer(bridge,target)
    status=c.status()
    self.assertEqual({k:status[k] for k in registers},{k:raw&65535 for k in registers})
    self.assertEqual(packet,before)
if __name__=='__main__':unittest.main()
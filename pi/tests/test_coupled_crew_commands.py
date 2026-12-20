import unittest
from coupled_crew_commands import CoupledCrewCommands
class CrewCommandsTests(unittest.TestCase):
 def setUp(self):
  self.calls=[];self.c=CoupledCrewCommands(lambda r:self.calls.append(('raw',r)),lambda:{'state':'live'},lambda k:self.calls.append(('key',k)),lambda s:self.calls.append(('shared',s)))
 def test_p27_wait_cannot_advance_only_one_computer(self):
  self.assertEqual(self.c({'command':'step','seconds':1}),{'state':'live'});self.assertEqual(self.calls,[('shared',1)])
 def test_key_uses_physical_contacts(self):
  self.c({'command':'key','key':'PRO'});self.assertEqual(self.calls,[('key','PRO')])
 def test_read_only_commands_delegate(self):
  r={'command':'memory','bank':0,'address':1};self.c(r);self.assertEqual(self.calls,[('raw',r)])
 def test_invalid_wait_does_not_execute(self):
  for s in (-1,.001,float('nan'),float('inf'),True,None):
   with self.assertRaises(ValueError):self.c({'command':'step','seconds':s})
  self.assertEqual(self.calls,[])
if __name__=='__main__':unittest.main()

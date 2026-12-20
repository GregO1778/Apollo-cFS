import copy,itertools,unittest
from ags_atca import AgsAtca,estimate
from lm_control_data import rcs_configuration
from rcs_actuators import RcsActuators
class OutputFaultTests(unittest.TestCase):
 def test_512_fault_power_authority_isolation_combinations(self):
  count=0
  for index,fault,powered,failed,selected,isolated in itertools.product(range(16),('stuck_on','stuck_off'),*((False,True),)*4):
   c=estimate();c.update(powered=powered,failed=failed);masks=[0,0];masks[index//8]=1<<(index%8);c['output_faults']={fault:masks}
   a=AgsAtca(c);a.words=masks[:] if fault=='stuck_off' else [0,0];a.until=1
   r=RcsActuators(rcs_configuration([6.3,0,0]));j=next(j for j in r.jets if j['channel']==5+index//8 and j['bit']==1+index%8)
   contact=0o77777&~(1<<(j['crew_disable_bit']-1)) if isolated else 0o77777
   words=a.commands(.02,[0]*17,[0,0,0],r.jets,selected,contact)
   expected=masks if fault=='stuck_on' and powered and not failed and selected else [0,0]
   self.assertEqual(words,expected);self.assertEqual(a.snapshot()['jet_words'],expected)
   r.step(.02,*words,True,contact);self.assertEqual(j['impulse_n_s']>0,bool(any(expected) and not isolated));count+=1
  self.assertEqual(count,512)
 def test_power_cycle_does_not_heal_fault_or_replay_old_command(self):
  a=AgsAtca(dict(estimate(),output_faults={'stuck_on':[2,0]}));jets=rcs_configuration([6.3,0,0])['jets']
  self.assertEqual(a.commands(0,[0]*17,[0,0,0],jets,True,0o77777),[2,0])
  a.set_power(False,.01);self.assertEqual(a.snapshot()['jet_words'],[0,0]);a.set_power(True,.02)
  self.assertEqual(a.commands(.02,[0]*17,[0,0,0],jets,True,0o77777),[2,0])
  self.assertEqual(a.commands(.03,[0]*17,[0,0,0],jets,False,0o77777),[0,0])
 def test_invalid_injection_is_atomic_and_caller_cannot_mutate(self):
  a=AgsAtca(estimate());a.last_seconds=1;before=copy.deepcopy(a.__dict__)
  for faults,t in (({'bad':[0,0]},1),({'stuck_on':[256,0]},1),({'stuck_on':[True,0]},1),({'stuck_on':[1,0],'stuck_off':[1,0]},1),({'stuck_on':[1,0]},.5)):
   with self.assertRaises(ValueError):a.set_output_faults(faults,t)
   self.assertEqual(a.__dict__,before)
  f={'stuck_on':[1,0]};a.set_output_faults(f,1);f['stuck_on'][0]=2;self.assertEqual(a.config['output_faults'],{'stuck_on':[1,0]})
if __name__=='__main__':unittest.main()

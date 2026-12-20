import copy,itertools,unittest
from ags_atca import AgsAtca,estimate
from ags_ces_contacts import feedback
import test_ags_atca as fixture
import test_sensor_recovery as recovery
class ModeFaultTests(unittest.TestCase):
 def test_48_mode_power_authority_manual_combinations(self):
  jets=fixture.AtcaTests().setup_vehicle().rcs.jets
  for fault,requested,power,selected,manual in itertools.product(('none','stuck_auto','stuck_attitude_hold'),('auto','attitude_hold'),(False,True),(False,True),(False,True)):
   c=estimate();c.update(mode_fault=fault,mode_control=requested,powered=power);a=AgsAtca(c)
   mode=requested if fault=='none' else fault[6:];contacts=0o77777&~0o40000&~0o4 if manual else 0o77777
   word=feedback(0o777777,dict(channel30=0o77777,input31=contacts),False,False,a.mode)
   self.assertEqual(bool(word&0o20000),mode!='auto');self.assertEqual(a.mode,mode)
   commands=a.commands(0,[0]*17,[0]*3,jets,selected,0o77777,contacts)
   self.assertEqual(commands,[3,0] if power and selected and manual and mode=='attitude_hold' else [0,0])
 def test_fault_survives_crew_selection_and_power_cycle(self):
  c=estimate();c['mode_fault']='stuck_auto';a=AgsAtca(c);a.config['mode_control']='attitude_hold';a.set_power(False,1);a.set_power(True,2)
  self.assertEqual(a.mode,'auto');self.assertEqual(a.snapshot()['effective_mode'],'auto')
 def test_mode_fault_schema(self):
  for bad in ('auto',False,None,{},1):
   c=estimate();c['mode_fault']=bad
   with self.assertRaises(ValueError):AgsAtca(c)
 def test_recovery_rejects_stuck_auto_without_mutation(self):
  m=recovery.SensorRecoveryTests().model();m.restore_quarantined_supply();m.ags_atca.config['mode_fault']='stuck_auto';before=copy.deepcopy(m.snapshot())
  with self.assertRaisesRegex(ValueError,'ATCA contact faults'):m.recover_guidance_sensors(.02)
  self.assertEqual(before,m.snapshot())
if __name__=='__main__':unittest.main()

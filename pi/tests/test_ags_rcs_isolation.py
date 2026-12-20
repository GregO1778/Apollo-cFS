import copy,unittest
from rcs_actuators import RcsActuators
from lm_control_data import rcs_configuration

class IsolationTests(unittest.TestCase):
 def test_512_group_masks_across_both_response_models(self):
  for timed in (False,True):
   for mask in range(256):
    with self.subTest(timed=timed,mask=mask):
     c=rcs_configuration([6.3,0,0]);c.pop('timing',None)
     for j in c['jets']:j['time_constant_s']=0 if timed else .02
     if timed:c['timing']=dict(on_delay_s=.005,off_delay_s=.005,minimum_pulse_s=.02,ignition_propellant_kg=.00001,provenance='Explicit isolation test estimates')
     r=RcsActuators(c);r.step(.02,255,255,True,0o77777);before=r.snapshot();fuel=r.fuel
     r.step(.02,255,255,True,0o77777&~mask)
     for old,j in zip(before['jets'],r.jets):
      disabled=bool(mask&(1<<(j['crew_disable_bit']-1)))
      self.assertEqual(j['crew_disabled'],disabled)
      self.assertEqual(j['commanded'],not disabled)
      if disabled:self.assertEqual(j['impulse_n_s'],old['impulse_n_s']);self.assertEqual(j['level'],0)
      else:self.assertGreater(j['impulse_n_s'],old['impulse_n_s'])
     self.assertLessEqual(r.fuel,fuel)
     # Restoring contacts without a fresh ON cannot replay any delayed ignition.
     before=r.snapshot();r.step(.02,0,0,True,0o77777)
     for old,j in zip(before['jets'],r.jets):
      if mask&(1<<(j['crew_disable_bit']-1)):self.assertEqual(j['impulse_n_s'],old['impulse_n_s'])
 def test_invalid_contact_is_atomic(self):
  r=RcsActuators(rcs_configuration([6.3,0,0]));before=copy.deepcopy(r.snapshot())
  for word in (None,True,-1,0o100000):
   with self.assertRaises(ValueError):r.step(.02,255,255,True,word)
   self.assertEqual(r.snapshot(),before)
if __name__=='__main__':unittest.main()

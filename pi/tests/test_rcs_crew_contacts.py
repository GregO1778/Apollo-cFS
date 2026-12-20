import copy,unittest
from rcs_actuators import RcsActuators
from lunar_environment import LunarEnvironment
from test_rcs_actuators import jet,config,vehicle,lm
from spacecraft_controls import contact_events

def wired(bit=1,tau=.1):return {**jet(tau=tau),'crew_disable_bit':bit}

class CrewContactTests(unittest.TestCase):
 def test_each_contact_is_active_low_and_independent_of_other_bits(self):
  for bit in range(1,9):
   for word in (0o77777,1<<(bit-1)):
    a=RcsActuators(config([wired(bit,0)]))
    self.assertEqual(a.step(.02,1,0,True,word)['force_body_n'],[0,100,0])
    before=a.fuel
    self.assertEqual(a.step(.02,1,0,True,word&~(1<<(bit-1)))['burned_kg'],0)
    self.assertEqual(a.fuel,before);self.assertTrue(a.snapshot()['jets'][0]['crew_disabled'])
 def test_shared_contact_isolates_both_jets_without_cancelling_other_pairs(self):
  jets=[wired(tau=0),{**wired(tau=0),'name':'paired','channel':6},
        {**wired(2,0),'name':'independent','bit':2}]
  a=RcsActuators(config(jets))
  self.assertEqual(a.step(.02,3,1,True,0o77776)['force_body_n'],[0,100,0])
  self.assertEqual([j['commanded'] for j in a.jets],[False,False,True])
 def test_isolation_clears_valve_tail_and_reenable_starts_from_zero(self):
  a=RcsActuators(config([wired()]));first=a.step(.02,1,0,True,0o77777)
  self.assertGreater(a.jets[0]['level'],0)
  self.assertEqual(a.step(.02,1,0,True,0o77776)['force_body_n'],[0,0,0])
  self.assertEqual(a.jets[0]['level'],0)
  again=a.step(.02,1,0,True,0o77777)
  self.assertEqual(first,again)
 def test_contact_cannot_override_command_ownership_or_power(self):
  for selected,enabled,word in ((False,True,1),(True,False,1),(True,True,0)):
   c=config([wired()]);c['enabled']=enabled;a=RcsActuators(c)
   self.assertEqual(a.step(.02,word,0,selected,0o77777)['burned_kg'],0)
 def test_bad_configuration_and_missing_telemetry_fail_before_mutation(self):
  for bit in (0,9,True,1.0,None,'1'):
   with self.assertRaises(ValueError):RcsActuators(config([wired(bit)]))
  a=RcsActuators(config([wired()]));a.step(.02,1,0,True,0o77777)
  before=a.snapshot()
  for word in (None,-1,32768,False,1.0,'32767'):
   with self.assertRaises(ValueError):a.step(.02,1,0,True,word)
   self.assertEqual(a.snapshot(),before)
 def test_environment_rejects_missing_contact_before_main_engine_or_rotation(self):
  c=vehicle();c['rcs']=config([wired()]);m=LunarEnvironment(c);before=copy.deepcopy(m.snapshot())
  with self.assertRaises(ValueError):m.step(.02,0o777777,lm(channel5=1,channel11=0o10000))
  self.assertEqual(m.snapshot(),before)
 def test_crew_event_reaches_environment_with_no_force_torque_or_sensor_impulse(self):
  c=vehicle();c['armed']=False;c['rcs']=config([wired(tau=0)])
  active=LunarEnvironment(c);isolated=LunarEnvironment(c)
  word=0o77777
  for e in contact_events(0,{'thrusters_2_4_disabled':True}):
   self.assertEqual(e['address']&0x1ff,0o32)
   mask=1<<(e['address']>>9);word=(word&~mask)|(e['value']<<(e['address']>>9))
  for _ in range(20):
   active.step(.02,0o777777,lm(channel5=1,channel32=0o77777))
   isolated.step(.02,0o777777,lm(channel5=1,channel32=word))
  self.assertGreater(active.rate[2],0);self.assertEqual(isolated.rate,[0,0,0])
  self.assertGreater(active.pipa[1].total,0);self.assertEqual(isolated.pipa[1].total,0)
  self.assertEqual(isolated.rcs.burned,0)
 def test_existing_unwired_configuration_and_snapshot_are_unchanged(self):
  a=RcsActuators(config());self.assertFalse(a.requires_crew_contacts)
  a.step(.02,1,0,True)
  self.assertNotIn('crew_disabled',a.snapshot()['jets'][0])

if __name__=='__main__':unittest.main()

import copy,math,unittest,itertools
from lunar_environment import LunarEnvironment
from lm_flight_services import estimate
from test_lm_ces_staging import configuration
from test_propulsion_separation import state
from ags_atca import AgsAtca,estimate as atca
import test_ags_atca as atca_fixture

def crew(abort=False,ags=False,manual=False):return dict(channel30=(0 if abort else 0o10)|(0o1000 if ags else 0),channel32=0o77777,input31=0o37777 if manual else 0o77777)
def model():
 c=configuration();c['flight_services']=estimate();return LunarEnvironment(c)
class AttachedOutageTests(unittest.TestCase):
 def test_opt_in_and_fresh_crew_contacts_are_required_atomically(self):
  m=model();before=m.snapshot()
  for kwargs in ({},{'allow_attached':1}):
   with self.assertRaises(ValueError):m.isolate_guidance_power(**kwargs)
   self.assertEqual(m.snapshot(),before)
  m.isolate_guidance_power(allow_attached=True);before=m.snapshot()
  for value in (None,{},dict(crew(),unknown=1),dict(crew(),channel30=True),dict(crew(),input31=-1)):
   with self.assertRaises(ValueError):m.coast_without_guidance(.02,crew_contacts=value)
   self.assertEqual(before,m.snapshot())
 def test_quiet_attached_coast_keeps_all_hardware_clocks_and_no_release(self):
  m=model();before=m.snapshot();m.isolate_guidance_power(allow_attached=True)
  for _ in range(10):m.coast_without_guidance(.02,crew_contacts=crew())
  self.assertFalse(m.separated);self.assertFalse(m.engine);self.assertEqual(m.stage_events,[]);self.assertEqual(m.fuel,before['fuel_kg']);self.assertEqual(m.stage.fuel,2.)
  for clock in (m.elapsed,m.flight_services.seconds,m.staging_sequence.seconds,m.ces_sequence.seconds):self.assertAlmostEqual(clock,.2)
  self.assertFalse(m.flight_services.supplies['descent']['powered']);self.assertTrue(m.flight_services.supplies['ascent']['powered']);self.assertFalse(m.guidance_quarantine['navigation_valid'])
 def test_autonomous_abort_transfer_and_release_continue_without_guidance(self):
  m=model();m.isolate_guidance_power(allow_attached=True);physical=crew(abort=True)
  for _ in range(10):m.coast_without_guidance(.02,crew_contacts=physical)
  self.assertTrue(m.separated);self.assertEqual(len(m.stage_events),1);self.assertAlmostEqual(m.stage_events[0]['seconds'],.07,places=10)
  self.assertTrue(m.flight_services.transferred);self.assertTrue(m.flight_services.detached);self.assertFalse(m.radar.landing_powered);self.assertEqual(m.fuel,10.);self.assertFalse(m.engine)
  self.assertEqual(physical,crew(abort=True));self.assertEqual(m.guidance_quarantine['last_crew_contacts'],physical);self.assertEqual(m.guidance_quarantine['sensor_delivery'],'disconnected');self.assertFalse(m.guidance_quarantine['automatic_restart_permitted'])
  self.assertEqual(sum(e['event']=='ces_stage_fire' for e in m.ces_sequence.events),1)
  with self.assertRaises(ValueError):m.step(.02,0o775777,state())
 def test_ags_engine_permission_cannot_be_forged_by_isolated_outputs(self):
  c=configuration();c['flight_services']=estimate();c['ces_sequence']['require_ags_engine_on']=True;m=LunarEnvironment(c);m.isolate_guidance_power(allow_attached=True)
  for _ in range(10):m.coast_without_guidance(.02,crew_contacts=crew(abort=True,ags=True))
  self.assertFalse(m.ces_sequence.abort_latched);self.assertFalse(m.separated);self.assertFalse(m.engine)
 def test_supply_and_ces_fault_combinations_inhibit_physical_release(self):
  for ces,backup,transfer in itertools.product((False,True),repeat=3):
   c=configuration();c['flight_services']=estimate();c['ces_sequence']['powered']=ces;c['flight_services']['supplies']['ascent']['powered']=backup;c['flight_services']['transfer_failed']=not transfer;m=LunarEnvironment(c);m.isolate_guidance_power(allow_attached=True)
   for _ in range(10):m.coast_without_guidance(.02,crew_contacts=crew(abort=True))
   with self.subTest(ces=ces,backup=backup,transfer=transfer):self.assertEqual(m.separated,ces and backup and transfer);self.assertFalse(m.engine);self.assertFalse(m.guidance_quarantine['navigation_valid'])
 def test_primary_supply_restore_and_sensor_recovery_do_not_reconnect(self):
  m=model();m.rcs=atca_fixture.AtcaTests().setup_vehicle().rcs;m.ags_atca=AgsAtca(atca());m.isolate_guidance_power(allow_attached=True);m.coast_without_guidance(.02,crew_contacts=crew());m.restore_quarantined_supply()
  self.assertTrue(m.flight_services.supplies['descent']['powered']);self.assertFalse(m.flight_services.transferred)
  contacts=crew(ags=True,manual=True);contacts['channel30']|=4;signals=m.recover_guidance_sensors(.02,crew_contacts=contacts)
  self.assertIn('pipa',signals);self.assertFalse(m.separated);self.assertAlmostEqual(m.staging_sequence.seconds,m.elapsed);self.assertEqual(m.guidance_quarantine['sensor_delivery'],'reacquiring');self.assertFalse(m.guidance_quarantine['navigation_valid'])
  before=m.snapshot()
  for invalid in (crew(),crew(ags=True,manual=True),dict(contacts,channel30=contacts['channel30']&~0o1000),dict(contacts,channel30=contacts['channel30']&~0o10)):
   with self.assertRaises(ValueError):m.recover_guidance_sensors(.02,crew_contacts=invalid)
   self.assertEqual(m.snapshot(),before)
 def test_shutdown_tail_does_not_disappear_on_guidance_outage(self):
  c=configuration();c['flight_services']=estimate();c['descent_engine']['response_s']=.1;m=LunarEnvironment(c);s=state();s['channel30']=0o10;m.step(.02,0o777777,s);self.assertGreater(m.descent_engine.force,0);m.isolate_guidance_power(allow_attached=True)
  m.coast_without_guidance(.02,crew_contacts=crew(abort=True));self.assertGreater(m.descent_engine.force,0);self.assertFalse(m.separated)
  for _ in range(200):m.coast_without_guidance(.02,crew_contacts=crew(abort=True))
  self.assertTrue(m.separated);self.assertEqual(m.fuel,10.);self.assertGreater(m.descent_engine.burned,0);self.assertEqual(len(m.stage_events),1)
 def test_event_times_are_partition_invariant(self):
  models=[]
  for dt in (.02,.01,.005):
   m=model();m.isolate_guidance_power(allow_attached=True)
   for _ in range(round(.2/dt)):m.coast_without_guidance(dt,crew_contacts=crew(abort=True))
   models.append(m)
  for m in models:
   self.assertTrue(m.separated);self.assertAlmostEqual(m.stage_events[0]['seconds'],.07,places=10)
   self.assertEqual([e['event'] for e in m.ces_sequence.events],[e['event'] for e in models[0].ces_sequence.events])
   for a,b in zip(m.ces_sequence.events,models[0].ces_sequence.events):self.assertAlmostEqual(a['seconds'],b['seconds'],places=10)
 def test_cold_core_latch_does_not_silently_allow_retained_recovery(self):
  m=model();m.isolate_guidance_power(allow_attached=True);m.declare_guidance_core_loss(('AGS','LM'));before=m.snapshot()
  with self.assertRaises(ValueError):m.restore_quarantined_supply()
  self.assertEqual(m.snapshot(),before);self.assertEqual(m.guidance_quarantine['core_loss'],['AGS','LM'])
if __name__=='__main__':unittest.main(verbosity=2)

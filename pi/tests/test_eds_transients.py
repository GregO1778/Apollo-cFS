import copy,math,unittest
from saturn_eds_rates import EdsRates,estimate,AXES

def event(t,axis='pitch',channel=1,fault='high'):return dict(seconds=t,axis=axis,channel=channel,fault=fault)
def model(events):
 c=estimate();c['sensor_fault_schedule']=events;return EdsRates(c)
def step(m,t,airborne=True):m.advance(t,[0.,0.,0.],airborne=airborne,sii_mode=False,crew_enabled=True)
class ScheduledEdsTests(unittest.TestCase):
 def test_each_axis_requires_two_faults_and_repair_does_not_clear_latched_abort(self):
  for axis in AXES:
   for first in (1,2,3):
    second=first%3+1;m=model([event(.01,axis,first),event(.03,axis,second),event(.05,axis,first,'none'),event(.05,axis,second,'none')])
    step(m,.009);self.assertFalse(m.abort_latched);step(m,.02);self.assertFalse(m.abort_latched);step(m,.04);self.assertTrue(m.abort_latched);step(m,.06);self.assertTrue(m.abort_latched);self.assertFalse(m.overrate[axis]);self.assertEqual(m.next_fault,4)
 def test_no_duplicate_application_on_zero_length_observation(self):
  m=model([event(0.)]);step(m,0.);step(m,0.);self.assertEqual(m.next_fault,1);self.assertEqual(len(m.events),1)
 def test_crossed_event_is_recorded_at_actual_sample(self):
  m=model([event(.013)]);step(m,.012);step(m,.019);self.assertEqual(m.events[0]['scheduled_seconds'],.013);self.assertEqual(m.events[0]['seconds'],.019)
 def test_fault_does_not_bypass_ground_or_selector_inhibit(self):
  for ground in (True,False):
   m=model([event(.01),event(.01,channel=2)])
   if not ground:m.command(0o157,0.);m.command(0o137,0.)
   step(m,.02,airborne=not ground);self.assertTrue(m.overrate['pitch']);self.assertFalse(m.abort_latched)
 def test_invalid_observation_does_not_consume_schedule(self):
  m=model([event(.01)]);before=m.snapshot()
  with self.assertRaises(ValueError):m.advance(.02,[math.nan,0.,0.],airborne=True,sii_mode=False,crew_enabled=True)
  self.assertEqual(m.snapshot(),before);self.assertEqual(m.next_fault,0)
 def test_invalid_schedule_rejected_before_execution(self):
  for events in ([event(-1.)],[event(float('nan'))],[event(.1),event(.05)],[event(0.),event(0.)],[event(0.,channel=True)],[event(0.,fault='bad')],[event(0.,axis='bad')]):
   with self.subTest(events=events):
    with self.assertRaises(ValueError):model(events)
 def test_subsample_glitch_is_logged_but_not_falsely_sampled(self):
  m=model([event(.005),event(.005,channel=2),event(.01,fault='none'),event(.01,channel=2,fault='none')]);step(m,.02)
  self.assertFalse(m.abort_latched);self.assertFalse(m.overrate['pitch']);self.assertEqual(m.next_fault,4);self.assertTrue(all(x['seconds']==.02 for x in m.events))
 def test_empty_optional_schedule_preserves_exact_default_snapshot(self):
  a=EdsRates(estimate());b=model([])
  step(a,.02);step(b,.02);snap=b.snapshot();del snap['configuration']['sensor_fault_schedule'];self.assertEqual(a.snapshot(),snap)
if __name__=='__main__':unittest.main()


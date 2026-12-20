import unittest
from unittest.mock import patch
import test_cfs_live as base
from sustained_run import limits,RunTiming
from dsky_controls import hold_ticks

class LimitsTests(unittest.TestCase):
 def test_rejects_bad_limits_before_running(self):
  for value in (0,-1,3600.02,True,None,float('nan'),.03):
   with self.assertRaises((ValueError,TypeError)):limits(value)
  for value in (0,3601,True,None,float('inf')):
   with self.assertRaises((ValueError,TypeError)):limits(1,value)
  self.assertEqual(limits(3600,3600),(180000,3600.0))
 def test_hold_validation(self):
  self.assertEqual(hold_ticks('PRO',5),250)
  self.assertEqual(hold_ticks('ENTER'),10)
  for key,value in [('PRO',0),('PRO',10.02),('ENTER',1),('PRO',True)]:
   with self.assertRaises((ValueError,TypeError)):hold_ticks(key,value)
 def test_timing_counts_completed_intervals(self):
  t=RunTiming(10,20,2,30);t.update(10,10.03);t.update(10.03,10.04)
  self.assertEqual(t.data['completed_intervals'],2)
  self.assertEqual(t.data['intervals_over_20ms'],1)
  self.assertAlmostEqual(t.data['simulated_seconds_per_wall_second'],1)
  self.assertFalse(t.data['real_time_qualified'])

class SustainedTests(unittest.TestCase):
 setUp=base.LiveCfsTests.setUp
 tearDown=base.LiveCfsTests.tearDown
 request=base.LiveCfsTests.request
 run_command=base.LiveCfsTests.run_command
 def test_sustained_run_beyond_old_step_limit(self):
  self.run_command('connect');s=self.run_command('run',seconds=12)
  self.assertEqual(s['sequence'],600)
  self.assertEqual(s['last_run']['status'],'completed')
  self.assertEqual(s['last_run']['completed_intervals'],600)
 def test_run_cancel_finishes_barrier_and_reports_cancelled(self):
  self.run_command('connect')
  self.b.hook=lambda n,a:self.c.request_pause() if n=='CM' and a=='step' else None
  s=self.run_command('run',seconds=12)
  self.assertEqual(s['last_run']['status'],'cancelled')
  self.assertEqual(s['sequence'],1)
  self.assertEqual({x['step_sequence'] for x in self.b.states.values()},{1})
 def test_run_fault_does_not_count_partial_interval(self):
  self.run_command('connect')
  def fail(n,a):
   if n=='CM' and a=='step':raise TimeoutError('partial interval')
  self.b.hook=fail;r=self.c.command(self.request('run',seconds=12))
  self.assertFalse(r['ok'])
  self.assertEqual(r['state']['last_run']['status'],'faulted')
  self.assertEqual(r['state']['last_run']['completed_intervals'],0)
  self.assertTrue(r['state']['recovery']['required'])
 def test_run_wall_limit_stops_without_skipping_time(self):
  self.run_command('connect')
  clock=[0.0]
  def advance(n,a):
   if n=='LVDC' and a=='step':clock[0]+=1.1
  self.b.hook=advance
  with patch('cfs_live.time.monotonic',side_effect=lambda:clock[0]):
   s=self.run_command('run',seconds=12,wall_seconds=1)
  self.assertEqual(s['sequence'],1)
  self.assertEqual(s['last_run']['status'],'wall_limit')
  self.assertIsNone(s['fault'])
 def test_long_pro_hold_and_duplicate(self):
  self.run_command('connect');req=self.request('key',computer='LM',key='PRO',hold_seconds=5)
  r=self.c.command(req)
  self.assertTrue(r['ok']);self.assertEqual(self.c.sequence,255)
  self.assertEqual(r['state']['last_key']['hold_seconds'],5)
  before=len(self.b.calls);self.c.command(req);self.assertEqual(len(self.b.calls),before)

 def test_pacing_preserves_every_barrier(self):
  self.run_command('connect');s=self.run_command('run',seconds=.04,pace=True)
  self.assertEqual(s['sequence'],2)
  self.assertTrue(s['last_run']['paced'])
  self.assertGreaterEqual(s['last_run']['wall_seconds'],.04)
 def test_early_wait_rechecks_deadline_without_skipping_barrier(self):
  self.run_command('connect');clock=[0.0];waits=[]
  def early_wait(timeout):
   waits.append(timeout);clock[0]+=timeout/2 if len(waits)==1 else timeout
   return False
  with patch('cfs_live.time.monotonic',side_effect=lambda:clock[0]),patch.object(self.c.stop,'wait',side_effect=early_wait):
   s=self.run_command('run',seconds=.04,pace=True)
  self.assertEqual(s['sequence'],2);self.assertEqual(len(waits),3)
  self.assertEqual(s['last_run']['wall_seconds'],.04)
  self.assertEqual(s['last_run']['status'],'completed')
 def test_cancel_during_pacing_does_not_repeat_wait(self):
  self.run_command('connect');clock=[0.0]
  def cancel(timeout):
   self.c.stop.set();return True
  with patch('cfs_live.time.monotonic',side_effect=lambda:clock[0]),patch.object(self.c.stop,'wait',side_effect=cancel) as wait:
   s=self.run_command('run',seconds=.04,pace=True)
  self.assertEqual(wait.call_count,1);self.assertEqual(s['sequence'],1)
  self.assertEqual(s['last_run']['status'],'cancelled')
 def test_invalid_pacing_never_writes(self):
  self.run_command('connect');before=len(self.b.calls)
  r=self.c.command(self.request('run',seconds=1,pace='yes'))
  self.assertFalse(r['ok']);self.assertEqual(len(self.b.calls),before)

if __name__=='__main__':unittest.main()

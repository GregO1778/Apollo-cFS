import copy,math,threading,unittest,uuid
from fractions import Fraction
from cfs_live import LiveCfs
from validate_original_cfs import RATES
from original_cfs_client import TARGETS

class FakeBridge:
 def __init__(self,sequence=0):
  self.closed=False;self.calls=[];self.fail_pause=False;self.hook=None;self.external=False
  self.states={n:dict(computer=n,cycles=math.ceil(rate*Fraction(sequence,50)),scheduler_ticks=0,paused=1,fault=0,step_sequence=sequence,command_count=0,rejected_commands=0,state=dict(cycles=math.ceil(rate*Fraction(sequence,50)),channel33=0,channel12=0,ports=[0o777777]*17,discrete_inputs=0o777777,cdu_zero_assertions=0,cdu_zero_cycle=0)) for n,rate in RATES.items()}
 def wait(self,predicate):
  for s in self.states.values():s['scheduler_ticks']+=1
  if self.external:self.states['LM']['command_count']+=1
  if not predicate():raise TimeoutError('fake missing telemetry')
 def command(self,n,action,address=0,value=0):
  if action=='pause' and self.fail_pause:raise TimeoutError('no pause response')
  self.calls.append((n,action,address,value));s=self.states[n];s['command_count']+=1
  if action=='step':s['step_sequence']=address;s['cycles']=math.ceil(RATES[n]*Fraction(address,50));s['state']['cycles']=s['cycles']
  if action=='pause':s['paused']=1
  if action=='navigation_pop':s['navigation_available']=0
  if self.hook:self.hook(n,action)
  return s
 def close(self):self.closed=True

class LiveCfsTests(unittest.TestCase):
 def setUp(self):self.b=FakeBridge();self.c=LiveCfs(lambda:self.b)
 def tearDown(self):self.c.close()
 def request(self,name,**kw):return dict(command=name,request_id=str(uuid.uuid4()),session_id=self.c.session_id,revision=self.c.revision,**kw)
 def run_command(self,name,**kw):
  r=self.c.command(self.request(name,**kw));self.assertTrue(r['ok'],r.get('error'));return r['state']
 def test_connect_preserves_existing_barrier_and_continues(self):
  self.b=FakeBridge(3250);s=self.run_command('connect');self.assertEqual(s['seconds'],65)
  self.assertEqual(self.run_command('step',seconds=.04)['seconds'],65.04)
 def test_duplicate_request_cannot_advance_twice(self):
  self.run_command('connect');c=self.request('step',seconds=.02);first=self.c.command(c);calls=len(self.b.calls)
  self.assertEqual(self.c.command(c),first);self.assertEqual(len(self.b.calls),calls)
  with self.assertRaisesRegex(ValueError,'reused'):self.c.command({**c,'seconds':.04})
 def test_stale_revision_and_old_session_rejected_without_writes(self):
  old=self.request('step',seconds=.02);self.run_command('connect');before=len(self.b.calls)
  with self.assertRaisesRegex(ValueError,'State changed'):self.c.command(old)
  c=self.request('step',seconds=.02);c['session_id']='other'
  with self.assertRaisesRegex(ValueError,'session'):self.c.command(c)
  self.assertEqual(len(self.b.calls),before)
 def test_invalid_input_does_not_fault_or_write(self):
  self.run_command('connect');before=len(self.b.calls)
  r=self.c.command(self.request('input',computer='LM',action='input',address=-1,value=0))
  self.assertFalse(r['ok']);self.assertIsNone(r['state']['fault']);self.assertEqual(len(self.b.calls),before)
 def test_outside_command_faults_and_stops(self):
  self.run_command('connect');self.b.external=True;s=self.c.refresh()
  self.assertIn('outside',s['fault']);self.assertTrue(s['all_computers_paused'])
 def test_pause_failure_never_claims_confirmed_pause(self):
  self.run_command('connect');self.b.fail_pause=True;s=self.c.request_pause()['state']
  self.assertFalse(s['all_computers_paused']);self.assertIn('Pause unconfirmed',s['fault']);self.b.fail_pause=False
 def test_explicit_pause_failure_returns_failed_receipt(self):
  self.run_command('connect');self.b.fail_pause=True;r=self.c.command(self.request('pause'))
  self.assertFalse(r['ok']);self.assertFalse(r['state']['all_computers_paused']);self.b.fail_pause=False
 def test_pause_during_run_finishes_whole_barrier(self):
  self.run_command('connect')
  def stop(n,a):
   if a=='step' and n=='LM':self.c.request_pause()
  self.b.hook=stop;s=self.run_command('step',seconds=1)
  self.assertEqual(s['sequence'],1);self.assertTrue(all(x['step_sequence']==1 for x in s['computers'].values()))
 def test_vehicle_attach_after_initialization_persists_between_requests(self):
  self.run_command('connect');self.run_command('step',seconds=.04);s=self.run_command('vehicle',configuration={})
  self.assertEqual(s['vehicle_started_at'],.04)
  self.run_command('step',seconds=.02);s=self.run_command('step',seconds=.02)
  self.assertAlmostEqual(s['vehicle']['seconds'],.04);self.assertEqual(s['seconds'],.08)
 def test_owned_wires_rejected_before_application(self):
  self.run_command('connect');self.run_command('vehicle',configuration={});before=len(self.b.calls)
  r=self.c.command(self.request('input',computer='LM',action='pipa_batch',address=0o37,value=1))
  self.assertFalse(r['ok']);self.assertEqual(len(self.b.calls),before)
 def test_procedure_uses_relative_time_and_checks(self):
  self.run_command('connect');self.run_command('step',seconds=.04)
  p=dict(name='after initialization',duration=.04,events=[dict(at=0,computer='LM',action='input',address=13,value=17)],checks=[dict(at=.04,computer='LM',path=['step_sequence'],equals=4)])
  s=self.run_command('procedure',procedure=p);self.assertTrue(s['last_procedure']['passed']);self.assertEqual(s['last_procedure']['start_seconds'],.04)
 def test_partial_step_failure_freezes_vehicle(self):
  self.run_command('connect');self.run_command('vehicle',configuration={})
  def fail(n,a):
   if a=='step' and n=='CM':raise RuntimeError('simulated transport loss')
  self.b.hook=fail;r=self.c.command(self.request('step',seconds=.02))
  self.assertFalse(r['ok']);self.assertEqual(r['state']['sequence'],0);self.assertEqual(r['state']['vehicle']['seconds'],0);self.assertIsNotNone(r['state']['fault'])
 def test_disconnect_preserves_engine_state_but_clears_coupling(self):
  self.run_command('connect');self.run_command('step',seconds=.02);self.run_command('vehicle',configuration={});s=self.run_command('disconnect')
  self.assertFalse(s['connected']);self.assertIsNone(s['vehicle']);self.assertEqual(self.b.states['LM']['step_sequence'],1)

if __name__=='__main__':unittest.main()

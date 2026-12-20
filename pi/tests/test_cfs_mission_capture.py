import copy,math,tempfile,unittest
from fractions import Fraction
from cfs_mission_capture import Capture,drain,source_manifest
from mission_wire_history import CLOCKS,PROGRAMS,verify

class Bridge:
 def __init__(self):
  self.states={n:dict(computer=n,cycles=0,scheduler_ticks=0,paused=1,fault=0,step_sequence=0,state=dict(output_writes=0,cycles=0)) for n in CLOCKS};self.queues={n:[] for n in CLOCKS};self.enabled=set();self.calls=[];self.fail=None
 def command(self,n,action,*args):
  self.calls.append((n,action))
  if self.fail==(n,action):raise TimeoutError('missing receipt')
  s=self.states[n]
  if action=='wire_enable':
   if n in self.enabled:raise ValueError('already owned')
   self.enabled.add(n)
  elif action=='wire_pop':
   q=self.queues[n];s['wire_available']=int(bool(q))
   if q:s.update({'wire_'+k:v for k,v in q.pop(0).items()})
  return s
 def step(self,sequence):
  for n,(num,den) in CLOCKS.items():
   s=self.states[n];s.update(cycles=math.ceil(Fraction(sequence*den,50*num)),step_sequence=sequence)
   s['state']['cycles']=s['cycles'];s['state']['output_writes']+=1;self.queues[n].append(dict(sequence=s['state']['output_writes'],cycle=s['cycles'],address=0o34,value=0o777777 if n=='AGS' else 0o77777))

def sources():return {n:dict(program=PROGRAMS[n],clock_seconds=list(c),image_sha256='1'*64,engine_sha256='2'*64,definitions_sha256='3'*64) for n,c in CLOCKS.items()}
class CaptureTests(unittest.TestCase):
 def setUp(self):self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup);self.b=Bridge()
 def capture(self):
  c=Capture(self.b,self.tmp.name,'session',sources());self.addCleanup(lambda:c.abort('test cleanup') if c.active else None);return c
 def test_four_computer_history_reconciles_actual_widths_and_clocks(self):
  c=self.capture()
  for i in range(1,4):self.b.step(i);c.barrier(i)
  c.finish();r=verify(c.history.path);self.assertEqual(r['frames'],dict.fromkeys(CLOCKS,3));self.assertTrue(c.status()['complete'])
 def test_one_missing_receipt_is_not_retried_or_completed(self):
  c=self.capture();self.b.step(1);self.b.fail=('AGS','wire_pop')
  with self.assertRaises(TimeoutError):c.barrier(1)
  self.assertEqual(self.b.calls.count(('AGS','wire_pop')),1);self.assertFalse(c.status()['complete']);self.assertEqual(c.history.ledger.sequence,0)
 def test_partial_capture_enable_is_incomplete(self):
  self.b.fail=('AGS','wire_enable')
  with self.assertRaises(TimeoutError):self.capture()
  self.assertEqual(self.b.enabled,{'CM','LM'})
  from pathlib import Path
  with self.assertRaisesRegex(ValueError,'Incomplete'):verify(next(Path(self.tmp.name).glob('*.jsonl')))
 def test_second_owner_rejected_without_resetting_first_queue(self):
  c=self.capture();self.b.queues['CM']=[dict(sequence=1,cycle=0,address=1,value=2)]
  with self.assertRaisesRegex(ValueError,'owned'):self.capture()
  self.assertEqual(len(self.b.queues['CM']),1)
 def test_output_count_loss_and_leftover_outputs_fail_closed(self):
  for missing in (True,False):
   self.b=Bridge();c=self.capture();self.b.step(1)
   if missing:self.b.queues['AGS'].clear()
   c.barrier(1)
   if not missing:self.b.queues['AGS'].append(dict(sequence=2,cycle=self.b.states['AGS']['cycles'],address=1,value=2))
   with self.assertRaises(ValueError):c.finish()
   self.assertFalse(c.status()['complete'])
 def test_invalid_origin_is_rejected_before_any_command(self):
  self.b.states['AGS']['cycles']=1
  with self.assertRaises(ValueError):self.capture()
  self.assertEqual(self.b.calls,[])
 def test_overflow_bad_width_and_sequence_loss_fail(self):
  for change in ('fault','width','sequence'):
   self.b=Bridge();c=self.capture();self.b.step(1)
   if change=='fault':self.b.states['AGS']['fault']=5
   elif change=='width':self.b.queues['AGS'][0]['value']=1<<32
   else:self.b.queues['AGS'][0]['sequence']=2
   with self.assertRaises(ValueError):c.barrier(1)
   self.assertFalse(c.status()['complete'])
 def test_identified_runtime_mapping_requires_all_four_images(self):
  files={}
  for n,p in PROGRAMS.items():files['runtime/cf/'+(p+'.bin' if n!='LVDC' else 'AS512-runtime.tsv')]='1'*64;files['runtime/cf/orig_'+n.lower()+'.so']='2'*64
  self.assertEqual(source_manifest(dict(files=files),dict.fromkeys(CLOCKS,'3'*64)),sources())
  del files['runtime/cf/FP8.bin']
  with self.assertRaises(ValueError):source_manifest(dict(files=files),dict.fromkeys(CLOCKS,'3'*64))
if __name__=='__main__':unittest.main()

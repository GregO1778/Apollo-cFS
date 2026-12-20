import copy,unittest
from original_runtime import Computer
from retained_core_evidence import capture,assess
from types import SimpleNamespace
class RetentionTests(unittest.TestCase):
 def record(self,name):
  c=Computer('Luminary210' if name=='LM' else 'FP8');c.advance(.2)
  s=SimpleNamespace(bridge=None,computers={name:c});a=capture(s,name);c.command(dict(command='retained_reset'))
  return dict(computer=name,before=a,after=capture(s,name))
 def test_live_complete_memory_and_restart_state(self):
  for name in ('LM','AGS'):
   r=self.record(name);self.assertTrue(assess(r)['passed'],assess(r))
 def test_each_memory_word_corruption_is_rejected(self):
  for name in ('LM','AGS'):
   r=self.record(name)
   for i in range(len(r['after']['memory'])):
    r['after']['memory'][i]^=1;self.assertFalse(assess(r)['passed'],(name,i));r['after']['memory'][i]^=1
 def test_missing_memory_clock_and_unsafe_start_rejected(self):
  for name in ('LM','AGS'):
   r=self.record(name)
   for kind in ('short','clock','pc'):
    bad=copy.deepcopy(r)
    if kind=='short':bad['after']['memory'].pop()
    elif kind=='clock':bad['after']['cycles']+=1
    else:bad['after']['pc']+=1
    self.assertFalse(assess(bad)['passed'])
  r=self.record('AGS');r['after']['ports'][16]=0;self.assertFalse(assess(r)['passed'])

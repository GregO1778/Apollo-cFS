import unittest
from original_runtime import Computer
from erased_core_restart import execute,assess
class ErasedCoreTests(unittest.TestCase):
 def test_actual_erasure_and_original_boot(self):
  for name in ('LM','CM','AGS'):
   with self.subTest(name=name):
    f=execute(name);self.assertTrue(f['passed'],f['audit']);f['erased']['memory'][123]=1;self.assertFalse(assess(f)['passed'])
 def test_erased_execution_and_retained_reset_rejected_atomically(self):
  for program in ('Luminary210','Artemis072','FP8'):
   c=Computer(program);c.advance(.2);c.command({'command':'core_erase'});state=c.status();target=c.target
   for action in ('retained_reset','core_erase','input'):
    with self.assertRaises(ValueError):c.command({'command':action,'channel':0,'value':0})
    self.assertEqual(c.status(),state)
   with self.assertRaises(ValueError):c.advance(.02)
   self.assertEqual(c.target,target);self.assertEqual(c.lib.cpu_step(10),-1);self.assertEqual(c.lib.cpu_input(0,1),-1);self.assertEqual(c.status(),state)
 def test_missing_image_does_not_clear_loss(self):
  for program in ('Luminary210','FP8'):
   c=Computer(program);c.command({'command':'core_erase'});state=c.status()
   self.assertNotEqual(c.lib.cpu_core_restart(b'not-an-apollo-image'),0);self.assertEqual(c.status(),state)
 def test_restart_requires_explicit_loss(self):
  for program in ('Luminary210','FP8'):
   c=Computer(program);state=c.status()
   with self.assertRaises(ValueError):c.command({'command':'core_restart'})
   self.assertEqual(c.status(),state)

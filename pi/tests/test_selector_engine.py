import unittest
from selector_acceptance import native,STAGE
from original_runtime import Computer
from original_cfs_client import encode
class SelectorEngineTests(unittest.TestCase):
 def test_real_pio_instruction_feedback(self):
  r=native();self.assertEqual(len(r['events']),2)
 def test_enable_requires_new_lvdc(self):
  c=Computer('AS512')
  with self.assertRaises(ValueError):c.command(dict(command='selector_enable',powered_stage_mask=1))
  c.command(dict(command='selector_enable',powered_stage_mask=STAGE))
  with self.assertRaises(ValueError):c.command(dict(command='selector_enable',powered_stage_mask=STAGE))
  c=Computer('AS512');c.advance(.001)
  with self.assertRaises(ValueError):c.command(dict(command='selector_enable',powered_stage_mask=STAGE))
 def test_other_engines_reject_selector(self):
  c=Computer('Luminary210')
  with self.assertRaises(ValueError):c.command(dict(command='selector_enable',powered_stage_mask=STAGE))
 def test_protocol_operations(self):
  self.assertEqual(encode('LVDC','selector_enable',0,STAGE)[5],19)
  self.assertEqual(encode('LVDC','selector_pop')[5],20)
if __name__=='__main__':unittest.main()

import unittest
from lvda_switch_selector import *

STAGE=0o10000<<SHIFT
def frame(sequence,value,address=PORT,cycle=None):
 return dict(sequence=sequence,cycle=sequence if cycle is None else cycle,address=address,value=value)
class SelectorTests(unittest.TestCase):
 def test_normal_feedback_read_reset(self):
  s=SwitchSelector(STAGE);word=STAGE|(31<<SHIFT)
  s.consume(frame(1,word));self.assertEqual(s.feedback_word,(31^255)<<SHIFT)
  self.assertEqual(s.feedback(WORD_MASK)&~ADDRESS_MASK,WORD_MASK&~ADDRESS_MASK)
  s.consume(frame(2,READ|STAGE));s.consume(frame(3,READ|STAGE))
  self.assertEqual(s.drain(),[dict(sequence=2,cycle=2,stage_mask=STAGE,address=31,complemented=False)])
  s.consume(frame(4,0));self.assertEqual(s.feedback_word,0)
  s.consume(frame(5,word));s.consume(frame(6,READ|STAGE));self.assertEqual(s.executed,2)
 def test_complement_address_preserves_function(self):
  s=SwitchSelector(STAGE);s.consume(frame(1,STAGE|(73<<SHIFT)))
  s.consume(frame(2,STAGE|((73^255)<<SHIFT)))
  s.consume(frame(3,READ|STAGE));e=s.drain()[0]
  self.assertEqual(e['address'],73);self.assertTrue(e['complemented'])
 def test_unpowered_stage_has_no_feedback_or_event(self):
  s=SwitchSelector(0);s.consume(frame(1,STAGE|(17<<SHIFT)))
  self.assertEqual(s.feedback_word,0)
  s.consume(frame(2,READ));self.assertEqual(s.drain(),[])
 def test_reset_does_not_erase_executed_events(self):
  s=SwitchSelector(STAGE);s.consume(frame(1,STAGE));s.consume(frame(2,READ|STAGE))
  s.consume(frame(3,RESET));self.assertEqual(len(s.drain()),1)
  self.assertEqual(s.selected,0)
 def test_other_outputs_count_toward_sequence(self):
  s=SwitchSelector(STAGE);s.consume(frame(1,7,address=0o6));s.consume(frame(2,STAGE))
  self.assertEqual(s.sequence,2)
 def test_lost_frame_faults_and_cannot_continue(self):
  s=SwitchSelector(STAGE)
  with self.assertRaises(ValueError):s.consume(frame(2,STAGE))
  self.assertEqual(s.sequence,0)
  with self.assertRaises(ValueError):s.consume(frame(1,STAGE))
 def test_reversed_time_and_reserved_bits_rejected(self):
  for bad in [frame(2,STAGE,cycle=0),frame(2,STAGE|1),frame(2,READ|STAGE|(1<<SHIFT))]:
   s=SwitchSelector(STAGE);s.consume(frame(1,STAGE))
   with self.assertRaises(ValueError):s.consume(bad)
   self.assertEqual(s.sequence,1);self.assertEqual(s.executed,0)
 def test_overflow_does_not_execute_or_drop(self):
  s=SwitchSelector(STAGE,1)
  for n,v in enumerate((STAGE,READ|STAGE,0,STAGE),1):s.consume(frame(n,v))
  with self.assertRaises(ValueError):s.consume(frame(5,READ|STAGE))
  self.assertEqual(s.executed,1);self.assertEqual(len(s.drain()),1)
 def test_wrong_stage_read_is_rejected(self):
  s=SwitchSelector(STAGE);s.consume(frame(1,STAGE))
  with self.assertRaises(ValueError):s.consume(frame(2,READ|(0o400<<SHIFT)))
 def test_masks_match_assembled_as512_operands(self):
  from original_runtime import Computer
  c=Computer('AS512')
  # yaASM.src: AND =O13577 -> 15306; AND =O00377 -> 15346.
  self.assertEqual(c.lib.cpu_memory(2*48+0o14*3+2,(0o15306>>5)&255),NORMAL_MASK)
  self.assertEqual(c.lib.cpu_memory(2*48+0o14*3+2,(0o15346>>5)&255),ADDRESS_MASK)
  self.assertEqual(c.lib.cpu_memory(2*48+0o17*3+2,0o216),READ)
  self.assertEqual(c.lib.cpu_memory(2*48+0o17*3+2,0o217),RESET)
if __name__=='__main__':unittest.main()

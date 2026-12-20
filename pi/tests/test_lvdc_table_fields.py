import unittest
from lvdc_downlink_history import Decoder,TABLE_CHANNELS
from original.telemetry import SOURCE

def emit(d,address,word=0):
 return d.consume(dict(sequence=d.sequence+1,cycle=d.cycle+1,address=address,value=word))

class Compressed(unittest.TestCase):
 def test_source_and_marks(self):
  listing=SOURCE.read_text().splitlines()
  for ch,spec in TABLE_CHANNELS.items():
   self.assertEqual(listing[spec['source_line']-1].split()[:2],['PIO',format(ch,'03o')])
   d=Decoder()
   emit(d,0o206,3<<20)
   row=emit(d,ch,123)
   self.assertEqual(row['kind'],'table_end' if spec['end_marker'] else 'table_word')
   self.assertEqual(row['raw_word'],123)
   self.assertEqual(row['seconds'],2*168/2048000)
   self.assertFalse(row['phase_scale_selected'])
 def test_stale_and_aliased_modes(self):
  d=Decoder()
  self.assertEqual(emit(d,0o404)['kind'],'unclassified_output')
  emit(d,0o206,3<<20)
  emit(d,0o404)
  self.assertEqual(emit(d,0o404)['kind'],'interrupted_output')
  emit(d,0o206,2<<20)
  self.assertEqual(emit(d,0o41)['kind'],'telemetry_field')
  self.assertEqual(d.status()['table_words'],1)
 def test_gap(self):
  d=Decoder()
  emit(d,0o206,3<<20)
  with self.assertRaises(ValueError):d.consume(dict(sequence=3,address=0o410,cycle=3,value=1))

 def test_rescale(self):
  d=Decoder()
  emit(d,0o206,2<<20)
  self.assertEqual(emit(d,0o20,0o232723270>>1)['scale_exponent'],27)
  emit(d,0o206,2<<20)
  with self.assertRaises(ValueError):emit(d,0o20,0o232723270>>1)
 def test_interrupt_is_not_sender_identity(self):
  d=Decoder()
  emit(d,0o206,0)
  emit(d,0o20)
  x=emit(d,0o451)
  self.assertEqual(x['kind'],'interrupted_output')
  self.assertFalse(x['sender_verified'])

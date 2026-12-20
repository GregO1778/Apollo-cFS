import copy,json,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
import csm_sps_loads as m

class LoadsTests(unittest.TestCase):
 def test_published_subset_and_pages(self):
  c=m.catalog()
  self.assertEqual(c['blocks'][0]['pdf_pages'],[7])
  self.assertEqual(c['blocks'][1]['pdf_pages'],[18,19])
  self.assertEqual(int(c['blocks'][1]['words_octal'][0],8),64)
 def test_wrong_rope_rejected_before_transport(self):
  class Lm:program='Luminary210'
  with patch.object(m,'apply_block') as transport:
   with self.assertRaises(ValueError):m.load(Lm())
   transport.assert_not_called()
 def test_altered_load_rejected_before_pdf_or_transport(self):
  d=m.catalog();d['blocks'][1]['words_octal'][0]='00075'
  with patch.object(Path,'read_text',return_value=json.dumps(d)):
   with self.assertRaisesRegex(ValueError,'catalog'):m.catalog()
 def test_altered_pdf_rejected(self):
  with patch.object(Path,'read_bytes',return_value=b'changed'):
   with self.assertRaisesRegex(ValueError,'PDF changed'):m.catalog()
 def test_transport_uses_original_p27_and_keeps_trim_separate(self):
  class Cm:program='Artemis072'
  with patch.object(m,'apply_block',return_value={'passed':True}) as t:
   r=m.load(Cm())
   self.assertTrue(r['passed']);self.assertFalse(r['complete_mission_initialization'])
   self.assertEqual([c.args[1] for c in t.call_args_list],[0o1763,0o3013])

if __name__=='__main__':unittest.main()

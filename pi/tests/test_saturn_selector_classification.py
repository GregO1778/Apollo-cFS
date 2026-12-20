import tempfile,unittest
from pathlib import Path
from saturn_selector_coverage import inventory
class SelectorClassificationTests(unittest.TestCase):
 def test_source_template_is_not_a_physical_consumer(self):
  r=inventory('original/programs/AS512/GFP_DATA_PACK.lvdc');row=next(x for x in r['selectors'] if x['address']=='IU/000')
  self.assertTrue(row['source_template_only']);self.assertFalse(row['physical_consumer_implemented']);self.assertEqual(r['counts']['source_templates'],1)
 def test_observed_zero_address_is_never_exempted(self):
  r=inventory('original/programs/AS512/GFP_DATA_PACK.lvdc',[dict(stage_mask=0o40000000,address=0)])
  self.assertFalse(r['selectors'][0]['source_template_only']);self.assertEqual(r['counts']['unresolved'],1)
 def test_different_zero_statement_requires_review(self):
  with tempfile.TemporaryDirectory() as t:
   p=Path(t)/'source.lvdc';p.write_text('S.OTHER SS1 IU,000,1.0 UNKNOWN\n')
   self.assertEqual(inventory(p)['counts']['unresolved'],1)
if __name__=='__main__':unittest.main()

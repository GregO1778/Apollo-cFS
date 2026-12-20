import json
from pathlib import Path
import unittest
from apollo17_navigation_parameters import assess_pair, verify, native_acceptance
ROOT = Path(__file__).resolve().parents[1]

class PublishedNavigationTests(unittest.TestCase):
    def data(self):
        return json.loads((ROOT/'references/apollo17-navigation-parameters.json').read_text())

    def test_visually_corrected_published_values_agree(self):
        r=verify()
        self.assertEqual(r['blocked_blocks'], [])
        self.assertFalse(r['complete_flight_load'])
        self.assertFalse(r['full_navigation_initialization_validated'])
        lm={b['name']:b for b in r['computers']['LM']['blocks']}
        cm={b['name']:b for b in r['computers']['CM']['blocks']}
        self.assertEqual(lm['RLS']['words'],cm['RLS']['words'])
        self.assertNotEqual(lm['RLS']['address'],cm['RLS']['address'])
        self.assertTrue(all(c['passed'] for c in lm['504LM']['comparisons']))
        self.assertTrue(cm['504LM']['comparisons'][2]['passed'])
        self.assertEqual(cm['504LM']['words'][-1],0o52362)

    def test_signed_zero_and_quantization(self):
        self.assertEqual(assess_pair([0o77777,0o77777],0,'0')['decoded'],0)
        self.assertTrue(assess_pair([0,1],0,str(2**-28))['passed'])
        with self.assertRaises(ValueError): assess_pair([0,0o77777],0,'0')

    def test_reject_catalog_corruption(self):
        changes=[
            lambda d:d['computers']['LM'].update(program='Artemis072'),
            lambda d:d['computers']['LM'].update(sha256='0'*64),
            lambda d:d['computers']['LM']['blocks'][0].update(address_octal='0077'),
            lambda d:d['computers']['LM']['blocks'][0].update(scale_exponent=True),
            lambda d:d['computers']['LM']['blocks'][0]['words_octal'].__setitem__(0,'00008'),
            lambda d:d['computers']['LM']['blocks'][0]['words_octal'].__setitem__(0,'00001'),
            lambda d:d['computers']['CM']['blocks'][1]['words_octal'].__setitem__(5,'52336'),
            lambda d:d['computers']['LM']['blocks'].pop(),
            lambda d:d['computers']['LM']['blocks'][0].update(printed_values=[])]
        for change in changes:
            with self.subTest(change=change):
                d=self.data();change(d)
                with self.assertRaises(ValueError):verify(d)

    def test_original_p27_readback(self):
        r=native_acceptance()
        self.assertTrue(r['passed'],r)
        for result in r['transport'].values():
            self.assertTrue(result['all_blocks_retained'])
            self.assertTrue(result['blocked_blocks_unchanged'])
            self.assertEqual(result['reference_matrix_valid'],0)

if __name__=='__main__': unittest.main()

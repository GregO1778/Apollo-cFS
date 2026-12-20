import json
from pathlib import Path
import unittest
from validate_navigation_receiver import run


def fixture():
    return json.loads((Path(__file__).resolve().parents[1]/'scenarios/cfs-ags-initialization-receiver.json').read_text())


class NavigationReceiverTests(unittest.TestCase):
    def test_original_code_collects_all_sixteen_words(self):
        r = run(fixture())
        self.assertTrue(r['passed'],r.get('error'))
        self.assertEqual(r['final_receiver']['buffer'],[8*i for i in range(1,17)])
        self.assertFalse(r['full_navigation_initialization_validated'])

    def test_wrong_identifier_does_not_initialize(self):
        p = fixture(); p['events'][3]['value'] = 0o77774 << 2
        p['checks'] = [dict(at=6,computer='AGS',path=['state','navigation_initialization','word_count'],equals=0),
            dict(at=6,computer='AGS',path=['state','navigation_initialization','data_received_flag'],equals=0)]
        r = run(p); self.assertTrue(r['passed'],r.get('error'))

    def test_zero_and_signed_word_boundaries(self):
        p = fixture(); words = [0,1,0o37777,0o40000,0o77777]+list(range(5,16))
        for event,word in zip(p['events'][4:],words): event['value'] = 0o400000 | (word<<2)
        for check,word in zip(p['checks'][:16],words): check['equals'] = (word<<3)&0o777777
        r = run(p); self.assertTrue(r['passed'],r.get('error'))

    def test_truncated_list_does_not_claim_completion(self):
        p = fixture(); p['events'].pop()
        p['checks'] = [dict(at=6,computer='AGS',path=['state','navigation_initialization','word_count'],equals=15),
            dict(at=6,computer='AGS',path=['state','navigation_initialization','data_received_flag'],equals=0)]
        r = run(p); self.assertTrue(r['passed'],r.get('error'))


if __name__ == '__main__': unittest.main()

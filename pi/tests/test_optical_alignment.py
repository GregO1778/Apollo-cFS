import copy
import unittest
from agc_state_units import decode, decode_arithmetic
from lm_star_alignment import procedure, assess
from navigation_initialization import run_native

class OpticalAlignmentTests(unittest.TestCase):
    def test_original_p51_computes_matrix_from_marks(self):
        report=run_native({'procedure':procedure()})
        self.assertTrue(report['passed'],report.get('error'))
        self.assertTrue(assess(report)['passed'])
        self.assertEqual(report['final_computers']['LM']['state']['dsky']['program'],'00')
        self.assertFalse(assess(report)['physical_alignment_validated'])

    def test_missing_y_marks_cannot_establish_valid_matrix(self):
        p=procedure();p['events']=[e for e in p['events'] if not(e['address']==0o16 and e['value']==8)]
        p['checks']=[dict(at=p['duration'],computer='LM',path=['state','pgns_initialization','reference_matrix_valid'],equals=0)]
        r=run_native({'procedure':p});self.assertTrue(r['passed'],r.get('error'))

    def test_arithmetic_pairs_and_signed_zeros(self):
        for words,units in [([1,0o77776],16383),([0o77776,1],-16383),
                            ([0,0o77776],-1),([0o77777,1],1),
                            ([0,0o77777],0),([0o77777,0],0),([0o20000,0o77777],1<<27)]:
            self.assertEqual(decode_arithmetic(words,1<<28),units)
        with self.assertRaises(ValueError):decode([1,0o77776],1)
        for words in ([True,0],[0,32768],[1]):
            with self.assertRaises(ValueError):decode_arithmetic(words,1)

if __name__=='__main__':unittest.main()

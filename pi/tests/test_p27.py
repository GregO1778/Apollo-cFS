import unittest
from agc_p27 import block_keys, matrix_bench, matrix_procedure
from procedure_schedule import validate

class P27Tests(unittest.TestCase):
    def test_original_update_and_cancel(self):
        r=matrix_bench()
        self.assertTrue(r['passed'])
        self.assertFalse(r['reference_matrix_valid'])
        self.assertNotEqual(r['loaded']['before'],r['loaded']['actual'])
    def test_reject_invalid_load_before_keys(self):
        for address,words in [(0,[1]),(0o377,[1,2]),(0o4000,[1]),(0o100,[]),
                              (0o100,[0]*19),(0o100,[True]),(0o100,[0o100000])]:
            with self.assertRaises(ValueError):block_keys(address,words)
        self.assertEqual(block_keys(0o100,[0])[-4:],['VERB','3','3','ENTER'])
    def test_cfs_schedule_checks_every_word_and_alignment_flag(self):
        p=matrix_procedure();validate(p)
        self.assertEqual(len(p['checks']),19)
        self.assertTrue(all(e['action']=='input' and e['address']==0o15 for e in p['events']))

if __name__=='__main__':unittest.main()

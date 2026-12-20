import unittest
from agc_p27 import apply_state_vector,state_vector_bench,state_vector_procedure,apply_physical_state
from original_runtime import OriginalSession
from procedure_schedule import validate

class StateVectorTests(unittest.TestCase):
    def test_physical_vector_through_original_program(self):
        s=OriginalSession()
        try:
            s.command({'command':'load','program':'Luminary210'})
            s.command({'command':'step','seconds':2})
            for k in ('RSET','VERB','3','7','ENTER','0','0','ENTER'):s.command({'command':'key','key':k})
            r=apply_physical_state(s,'LM',[1747400,0,0],[0,-1600,0],0)
            self.assertTrue(r['passed'])
            self.assertEqual(r['physical_encoding']['decoded_values'],[1747400,0,0,0,-1600,0,0])
            self.assertFalse(s.command({'command':'state'})['pgns_initialization']['reference_matrix_valid'])
        finally:s.close()
    def test_cfs_schedule_checks_both_vectors(self):
        p=state_vector_procedure();validate(p)
        self.assertEqual(len(p['checks']),29)
    def test_original_lm_and_csm_storage_are_independent(self):
        r=state_vector_bench()
        self.assertTrue(r['passed'])
        self.assertEqual([u['identifier_octal'] for u in r['updates']],['77775','00002'])
        self.assertNotEqual(r['updates'][0]['actual'],r['updates'][1]['actual'])
    def test_invalid_parameters_rejected_before_accessing_session(self):
        for vehicle,words,sphere in [('bad',[0]*14,'moon'),('LM',[0]*13,'moon'),
                                     ('CSM',[0]*14,'bad'),('LM',[True]*14,'moon')]:
            with self.assertRaises(ValueError):apply_state_vector(None,vehicle,words,sphere)

if __name__=='__main__':unittest.main()

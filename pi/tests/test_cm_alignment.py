import unittest
from cm_star_alignment import procedure, optical_counts
from navigation_initialization import run_native
from lm_star_alignment import assess, STARS
from original_runtime import OriginalSession
from procedure_schedule import validate

class CmAlignmentTests(unittest.TestCase):
    def test_original_cm_p51_calculates_matrix_from_optical_counters(self):
        p=procedure();r=run_native({'procedure':p})
        self.assertTrue(r['passed'],r.get('error'))
        self.assertTrue(assess(r,'CM')['passed'])
        self.assertEqual(r['final_computers']['CM']['state']['dsky']['program'],'00')
        self.assertEqual(r['final_computers']['CM']['state']['optics'],optical_counts(STARS[-1][1]))

    def test_optical_batch_bounds_and_counter_wrap(self):
        s=OriginalSession()
        try:
            s.command({'command':'load','program':'Artemis072'})
            for command in ({'axis':'bad','counts':1},{'axis':'shaft','counts':9},{'axis':'shaft','counts':True}):
                with self.assertRaises(ValueError):s.command({'command':'optics',**command})
            state=s.command({'command':'optics','axis':'shaft','counts':-1})
            self.assertEqual(state['optics'][1],32767)
            state=s.command({'command':'optics','axis':'shaft','counts':1})
            self.assertEqual(state['optics'][1],0)
            s.command({'command':'load','program':'Luminary210'})
            with self.assertRaises(ValueError):s.command({'command':'optics','axis':'shaft','counts':1})
        finally:s.close()
        p=procedure();e=next(e for e in p['events'] if e['action']=='optics_batch')
        p['events'].append(dict(e))
        with self.assertRaises(ValueError):validate(p)

if __name__=='__main__':unittest.main()

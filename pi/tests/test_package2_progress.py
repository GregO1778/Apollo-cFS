import copy
import unittest
from package2_progress import IDS, summarize

class Package2ProgressTests(unittest.TestCase):
    def rows(self):
        states = ('PASS', 'PASS', 'PARTIAL', 'PARTIAL', 'PARTIAL', 'PARTIAL', 'OPEN')
        return [dict(id=key, status=status, remaining='Retained scope') for key,status in zip(IDS,states)]
    def test_actual_fixed_row_denominator(self):
        r=summarize(self.rows())
        self.assertEqual((r['closed_rows'],r['total_rows'],r['closed_row_percent']),(2,7,28.6))
        self.assertEqual((r['partial_rows'],r['open_rows']),(4,1))
        self.assertFalse(r['package_complete']);self.assertIsNone(r['effort_completion_percent'])
    def test_partial_does_not_inflate_percentage(self):
        rows=self.rows();rows[-1]['status']='PARTIAL'
        self.assertEqual(summarize(rows)['closed_row_percent'],28.6)
    def test_missing_and_duplicate_ids_rejected(self):
        rows=self.rows()
        with self.assertRaises(ValueError):summarize(rows[:-1])
        rows[-1]['id']=rows[0]['id']
        with self.assertRaises(ValueError):summarize(rows)
    def test_unknown_state_and_empty_scope_rejected(self):
        for key,value in [('status','MOSTLY DONE'),('remaining','')]:
            rows=self.rows();rows[2][key]=value
            with self.assertRaises(ValueError):summarize(rows)
    def test_complete_requires_every_row_passed(self):
        rows=self.rows()
        for row in rows:row['status']='PASS'
        self.assertTrue(summarize(rows)['package_complete'])
        rows[-1]['status']='PARTIAL';self.assertFalse(summarize(rows)['package_complete'])
    def test_report_is_independent_copy_and_stable_order(self):
        rows=self.rows();report=summarize(list(reversed(rows)))
        report['rows'][0]['status']='OPEN'
        self.assertEqual(rows[0]['status'],'PASS')
        self.assertEqual([r['id'] for r in report['rows']],list(IDS))

if __name__=='__main__':unittest.main()

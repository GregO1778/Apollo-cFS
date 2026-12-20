import unittest
from saturn_motion_audit import audit,compare

class Motion(unittest.TestCase):
    def test_boundary(self):
        rows=[[0,7000000,0,0,0,0,0],[1,7000000,0,0,-7,0,0]]
        self.assertEqual(audit(rows,392e12)['uncertain_intervals'],[0])
        rows[1][4]=-8
        self.assertFalse(audit(rows,392e12)['spans_s'])
        rows[1][4]=-5
        self.assertEqual(audit(rows,392e12)['spans_s'],[[0,1]])

    def test_loss(self):
        for t in (0,2,float('nan')):
            with self.assertRaises(ValueError):
                audit([[0,7000000,0,0,0,0,0],[t,7000000,0,0,0,0,0]],392e12)

    def test_wrong_epoch(self):
        rows=dict(spans_s=[[0,1],[3,4],[6,10],[13,17]],uncertain_intervals=[])
        burns=[dict(start=dict(seconds=i),cutoffs=[dict(seconds=i+4)]) for i in (5,12)]
        self.assertEqual(len(compare(rows,burns)),2)
        with self.assertRaises(ValueError):compare(rows,burns[::-1])
        with self.assertRaises(ValueError):compare(dict(rows,uncertain_intervals=[6]),burns)
        with self.assertRaises(ValueError):compare(rows,burns[:1])

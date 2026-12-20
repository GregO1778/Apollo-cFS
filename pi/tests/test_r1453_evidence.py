import unittest
from escape_hold_certificate import certificate,check
from fp8_writer_history import classify


class BoundsTests(unittest.TestCase):
    def test_gap_free_exclusion(self):
        s=[(0,[1,0,0]),(1,[1,0,0]),(2,[0,1,0]),(11,[1,0,0])]
        r=certificate(s,0,11)
        self.assertTrue(check(s,r))
        r['pairs'][0]['minimum_rate']=0
        with self.assertRaises(ValueError):check(s,r)

    def test_static(self):
        s=[(0,[1,0,0]),(11,[1,0,0])]
        self.assertFalse(check(s,certificate(s,0,11)))

    def test_timeline(self):
        for times in ((0,1),(1,0,12),(0,0,12)):
            with self.assertRaises(ValueError):
                certificate([(t,[1,0,0]) for t in times],0,11)


class AttributionTests(unittest.TestCase):
    def test_writer_sensitive(self):
        self.assertEqual(classify(dict(field='QL',word=0,writer='1477'))['role'],'EONS10')
        self.assertEqual(classify(dict(field='QL',word=0,writer='5514'))['metres'],0)
        self.assertTrue(classify(dict(field='QL',word=16384,writer='5514'))['unresolved'])

    def test_initial(self):
        self.assertFalse(classify(dict(field='DD',word=0,writer='0000'))['transaction_observed'])
        for word,writer in [(1,'0000'),(0,'7215')]:
            self.assertTrue(classify(dict(field='DD',word=word,writer=writer))['unresolved'])

    def test_invalid(self):
        for v in (True,262144,-1):
            with self.assertRaises(ValueError):
                classify(dict(field='DD',word=v,writer='0000'))

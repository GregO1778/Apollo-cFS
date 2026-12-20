import unittest
from fp8_list_audit import ListAudit


class ListTests(unittest.TestCase):
    def feed(self, ids):
        a = ListAudit()
        for i, n in enumerate(ids):
            a.consume(dict(kind='telemetry_field', cycle=i, sequence=i, identification=dict(identifier=n)))
        return a

    def test_partial_both_ends(self):
        a = self.feed([49,50,*range(1,51),1,2])
        self.assertEqual(a.report()['partial_samples'],4)
        self.assertEqual(a.complete,1)
        self.assertEqual(a.report(), a.report())

    def test_break(self):
        a = self.feed([1,2,1,4,5])
        self.assertEqual([p['count'] for p in a.report()['fragments']], [2,1,2])
        self.assertIsNone(a.report()['inferred_loss'])

    def test_invalid(self):
        for n in [0,51,True]:
            with self.assertRaises(ValueError):
                self.feed([n])

    def test_rewind(self):
        a = self.feed([1,2])
        with self.assertRaises(ValueError):
            a.consume(dict(kind='telemetry_field', cycle=0, sequence=3, identification=dict(identifier=3)))

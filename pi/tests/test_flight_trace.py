import hashlib,json,unittest
from flight_trace import TraceRecords
class TraceTests(unittest.TestCase):
    def test_bounded_ordered_evidence_matches_independent_serialization(self):
        rows=[dict(cycle=i,value=i*17) for i in range(99)];t=TraceRecords();t.extend(rows)
        expected=hashlib.sha256(b''.join((json.dumps(r,sort_keys=True,separators=(',',':'))+'\n').encode() for r in rows)).hexdigest()
        self.assertEqual(t.snapshot()['ordered_sha256'],expected);self.assertEqual(t.snapshot()['record_count'],99)
        self.assertEqual(t[-12:],rows[-12:]);self.assertEqual(len(t.snapshot()['recent']),16)
        rows[-1]['value']=-1;self.assertNotEqual(t[-12:][-1],rows[-1])
    def test_reordering_and_omission_detected(self):
        a,b,c=TraceRecords(),TraceRecords(),TraceRecords()
        a.extend([1,2,3]);b.extend([3,2,1]);c.extend([1,3])
        self.assertEqual(len({t.snapshot()['ordered_sha256'] for t in (a,b,c)}),3)
        with self.assertRaises(ValueError):a.append(float('nan'))
        self.assertEqual(a.snapshot()['record_count'],3)
        with self.assertRaises(ValueError):a[-20:]

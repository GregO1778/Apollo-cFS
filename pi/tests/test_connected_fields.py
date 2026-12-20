import unittest
from as512_connected_fields import sources,entry,compressed

class Tables(unittest.TestCase):
    def test_sources(self):sources()
    def test_accelerometer(self):
        words=[(3<<16)+1,(1<<24)+(15<<12)+5,2<<24,3<<24]
        self.assertEqual(entry(3,words)['counts']['Z'],[15,5])
        words[2],words[3]=words[3],words[2]
        with self.assertRaises(ValueError):entry(3,words)
    def test_gimbal(self):
        w=[i<<23 for i in range(8)]
        w[0]+=1<<16
        w[4]+=2<<16
        w[6]+=(1<<22)+(100<<11)+14
        self.assertEqual(entry(1,w)['backup']['X'],dict(a=100,b=14,disagreement=True))
        w[4]+=1
        with self.assertRaises(ValueError):entry(1,w)
    def test_selector(self):
        self.assertEqual(entry(4,[0o1013<<16,5<<23])['kind'],'switch_selector')
        with self.assertRaises(ValueError):entry(4,[9<<16,5<<23])
    def test_reject_empty_end(self):
        with self.assertRaises(ValueError):compressed([[1,10,0o25,0x3ffffff]])
    def test_reject_short_end(self):
        with self.assertRaises(ValueError):compressed([[1,10,0o41,9<<16],[2,11,0o25,0x3ffffff]])
    def test_retain_tail(self):
        r=compressed([[1,10,0o41,9<<16]])
        self.assertEqual(r['open_tables'],[4])
        self.assertEqual(r['partial_entries'][4],[(1,9<<16)])

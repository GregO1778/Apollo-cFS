import unittest
from ags_downlink_history import Decoder
from fp8_history_values import Engineering


class Components(unittest.TestCase):
    def setUp(self):
        self.d=Decoder()
        self.e=Engineering(self.d)

    def sample(self,name,word):
        identifier=next(i for i,v in self.d.fields.items() if v['name']==name)
        for addr,val in [(0o37,identifier<<12),(0o36,word)]:
            n=self.d.sequence+1
            event=self.d.consume(dict(address=addr,value=val,sequence=n,cycle=n))
            self.e.enrich(event)
        return event

    def test_separate_time_components(self):
        for name,scale in [('TA1',2),('TA2',1/65536)]:
            item=self.sample(name,262143)
            self.assertEqual(item['engineering_value'],-scale)
            self.assertIn('component',item['component'])

    def test_distance(self):
        item=self.sample('Q1DEDA',1)
        self.assertAlmostEqual(item['engineering_value'],19.5072)
        self.assertIn('CDH',item['component'])

    def test_ambiguous(self):
        self.assertIn('EONS10',self.sample('QL',10)['unresolved_reason'])

    def test_contact(self):
        for word,expected in [(2048,False),(262143,False),(1024,True),(4096,True)]:
            self.assertEqual(self.sample('DISC1C',word)['ascent_engine_on_contact'],expected)

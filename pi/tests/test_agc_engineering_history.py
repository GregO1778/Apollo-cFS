import unittest
from agc_downlink_history import Definitions
from agc_engineering_history import extract, signed, schema


class TestEngineering(unittest.TestCase):
    def packet(self, prog='Artemis072', identity=0o77777, changes=None):
        words=[identity,0o77340]+[0]*198
        for index,value in (changes or {}).items():
            words[index]=value
        return Definitions(prog).decode(words)

    def test_signs(self):
        self.assertEqual([signed(x) for x in [0,32767,32766,16383]],[0,0,-1,16383])
        for x in (-1,True,32768):
            with self.assertRaises(ValueError):
                signed(x)

    def test_time_and_counts(self):
        p=self.packet(changes={100:1,101:2,143:32766})
        r=extract(p)
        self.assertEqual(r['TIME2']['arithmetic'],16386)
        self.assertEqual(r['PIPAX']['arithmetic'],-1)
        self.assertEqual(len(r),16)

    def test_mixed_signs_preserve_both_values(self):
        for prog,i in [('Artemis072',60),('Luminary210',52)]:
            for a,b,sign in [(1,32766,1),(32766,1,-1)]:
                v=extract(self.packet(prog,changes={i:a,i+1:b}))['VGTIGX']
                self.assertTrue(v['mixed_sign'])
                self.assertEqual(v['arithmetic'],sign*16383*100/2**21)
                self.assertNotEqual(v['display'],v['arithmetic'])

    def test_list_layout_and_tampering(self):
        p=self.packet(identity=0o77776)
        self.assertEqual(set(extract(p)),{'TIME2','TET'})
        p['raw_words'][101]=1
        with self.assertRaises(ValueError):
            extract(p)
        with self.assertRaises(ValueError):
            schema('Luminary210','77776')

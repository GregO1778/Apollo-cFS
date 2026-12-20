import unittest
from agc_reviewed_units import RULES, interpret
from agc_downlink_history import Definitions
from as512_pressure_budget import pressure_range

class ReviewTests(unittest.TestCase):
    def test_coverage(self):
        self.assertEqual(len(RULES),120)
        for p,i,n in [('Artemis072',0o77777,38),('Artemis072',0o77776,34),('Luminary210',0o77777,48)]:
            e=Definitions(p).decode([i,0o77340]+[0]*198)
            self.assertEqual(len(list(interpret(e))),n)

    def test_interface(self):
        w=[0o77777,0o77340]+[0]*198
        w[24:26]=[32767,17000]
        w[48:52]=[12289,12287,12288,1]
        w[126]=0o404
        e=Definitions('Luminary210').decode(w)
        d={x['index']:x['value'] for x in interpret(e)}
        for i,v in [(24,32767*75.04),(25,0),(48,-.644),(49,-1.212),(50,0),(51,5.395)]:
            self.assertAlmostEqual(d[i],v*.3048)
        self.assertEqual(w,e['raw_words'])
        next(x for x in e['fields'] if x['index']==24)['name']='mismatch'
        with self.assertRaises(ValueError):list(interpret(e))

    def test_pressure(self):
        self.assertEqual(pressure_range(2,5,.5,10),(0,25,337.5))
        for v in [-1,2,float('nan')]:
            with self.assertRaises(ValueError):pressure_range(2,5,v,10)


class ClockTests(unittest.TestCase):
    def test_clock_boundaries(self):
        from agc_packet_clock import PacketClock
        q=PacketClock()
        w=[0]*200
        w[101]=106
        q.observe(105,177854,w)
        self.assertEqual(q.report()['barrier_minus_end_ticks'],[16152]*2)
        with self.assertRaises(ValueError):q.observe(105,177854,w)
        with self.assertRaises(ValueError):q.observe(211,356079,w)
        w[101]=500
        with self.assertRaises(ValueError):q.observe(209,356079,w)
        w[101]=315
        q.observe(209,356079,w)
        self.assertEqual(q.report()['intervals_cs'],{209:1})

    def test_centered_inertia(self):
        from escape_passive_bound import inertia_interval
        self.assertEqual(inertia_interval([[8,1,0],[1,8,0],[0,0,8]]),(7,9))
        with self.assertRaises(ValueError):inertia_interval([[8,2,0],[1,8,0],[0,0,8]])


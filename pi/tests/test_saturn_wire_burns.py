import unittest
import json
from saturn_wire_burns import burns, correlate, replay


def event(n, address):
    return dict(stage_mask=2097152, cycle=n*2048000, sequence=n, address=address)


class TestBurns(unittest.TestCase):
    def setUp(self):
        self.events=[event(n,a) for n,a in enumerate((0o23,0o115,0o54,0o23,0o115),1)]
        self.plant=dict(propulsion=dict(events=[
            dict(kind='engine_start',stage='SIVB',seconds=i*168) for i in (1,4)],
            stages=dict(SIVB=dict(shutdowns=[
                dict(reason='selector',seconds=i*168,burn_number=n) for n,i in enumerate((2,5),1)]))))

    def test_redundancy(self):
        b=correlate(self.events,self.plant)
        self.assertEqual([len(x['cutoffs']) for x in b],[2,1])

    def test_late_duplicate_is_not_first_cutoff(self):
        self.plant['propulsion']['stages']['SIVB']['shutdowns'][0]['seconds']=504
        with self.assertRaises(ValueError):
            correlate(self.events,self.plant)

    def test_gaps_and_reversed_commands(self):
        for events in ([event(1,0o54)],self.events[1:],self.events[:1]+[event(2,0o23)]):
            with self.assertRaises(ValueError):
                burns(events)

    def test_no_implicit_success(self):
        r=replay(['[1,[]]'],dict(passed=False,error='halt'))
        self.assertFalse(r['complete'])
        for lines in ([],['[2,[]]'],['[1,[]]','[1,[]]']):
            with self.assertRaises(ValueError):
                replay(lines,dict(passed=False))

    def test_missing_frame(self):
        with self.assertRaises(ValueError):
            replay([json.dumps([1,[dict(address=6,value=0,cycle=2,sequence=2)]])],dict(passed=False))

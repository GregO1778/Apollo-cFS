import copy,unittest
from sii_relay_acceptance import assess
class TraceTests(unittest.TestCase):
    def fixture(self):
        addresses=(0o43,0o6,0o156,0o34,0o7,0o14,0o63)
        events=[dict(stage_mask=0o4000000,address=a,cycle=(i+1)*100) for i,a in enumerate(addresses)]
        rows=[dict(seconds=e['cycle']*168/2048000,address=e['address']) for e in events]
        return dict(events=events,plant={'propulsion':{'engine_relays':{'SII':{'events':rows}}}})
    def test_nominal_tb4_does_not_require_tb4a_command(self):
        r=assess(self.fixture());self.assertTrue(r['passed']);self.assertFalse(r['alternate_cutoff_observed'])
    def test_missing_extra_wrong_time_and_undelivered_alternate_fail(self):
        for failure in ('missing','extra','time','alternate'):
            c=self.fixture();rows=c['plant']['propulsion']['engine_relays']['SII']['events']
            if failure=='missing':rows.pop()
            if failure=='extra':rows.append(dict(rows[-1]))
            if failure=='time':rows[0]['seconds']+=.001
            if failure=='alternate':c['events'].append(dict(stage_mask=0o4000000,address=0o104,cycle=1000))
            self.assertFalse(assess(c)['passed'])
if __name__=='__main__':unittest.main()

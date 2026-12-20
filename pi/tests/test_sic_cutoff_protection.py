import unittest,itertools
from sic_cutoff_protection import SicCutoffProtection,estimate
from saturn_propulsion import SaturnPropulsion,bench_configuration
from saturn_propulsion_acceptance import advance_to
class SicProtectionTests(unittest.TestCase):
    def test_two_of_three_pressure_voting(self):
        for failures in itertools.product((False,True),repeat=3):
            c=estimate();c['failed_low_switches'][0]=list(failures);p=SicCutoffProtection(c);p.command('SIC',0o142,0)
            self.assertEqual(p.evaluate(.02,[1]*5,.01),[0] if sum(failures)>=2 else [])
    def test_individual_multiple_and_inhibited_windows(self):
        p=SicCutoffProtection(estimate());self.assertEqual(p.evaluate(0,[0,0,1,1,1],.01),[])
        p.command('SIC',0o142,14);self.assertEqual(p.evaluate(14,[0,0,1,1,1],.01),[0,1])
        p.command('IU',0o61,30);self.assertEqual(p.evaluate(30,[0,0,1,1,1],.01),list(range(5)))
        p=SicCutoffProtection(estimate());p.command('SIC',0o142,14);p.command('IU',0o61,30);p.command('IU',0o16,137.9);p.command('IU',0o36,138.3)
        self.assertEqual(p.evaluate(138.3,[0,0,1,1,1],.01),[0,1])
    def test_only_adjacent_outboard_pairs_trip_all(self):
        for pair in itertools.combinations(range(5),2):
            p=SicCutoffProtection(estimate());p.command('SIC',0o37,138.5)
            pressures=[0 if i in pair else 1 for i in range(5)]
            adjacent=pair in ((0,1),(1,2),(2,3),(0,3))
            self.assertEqual(p.evaluate(139,pressures,.01),list(range(5)) if adjacent else [])
    def test_unpowered_protection_cannot_issue_cutoff(self):
        c=estimate();c['powered']=False;p=SicCutoffProtection(c)
        p.command('SIC',0o142,0);p.command('IU',0o61,0)
        self.assertEqual(p.evaluate(1,[0]*5,.01),[])
    def test_actual_failed_engine_supplies_propagate_to_remaining_engine_cutoff(self):
        c=bench_configuration();c['sic_cutoff_protection']=estimate(0)
        c['stages']['SIC']['engine_power']=dict(powered=True,failed=False,failed_engines=[1,2],provenance='Two physical supply failures')
        p=SaturnPropulsion(c);s=p.stages['SIC'];s['commands']=[True]*5;s['starts']=1
        advance_to(p,.8);self.assertEqual(s['fractions'][1:3],[0,0]);self.assertGreater(s['fractions'][4],.9)
        p._command('SIC',0o142);p._command('SIC',0o37);advance_to(p,.82)
        self.assertFalse(any(s['commands']));advance_to(p,1.5);self.assertLess(max(s['fractions']),.01)
if __name__=='__main__':unittest.main()

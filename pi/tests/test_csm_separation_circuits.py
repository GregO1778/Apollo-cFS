import copy,itertools,unittest
from csm_separation import CsmSeparation


def configured(a=True,b=True,failed_a=False,failed_b=False):
    from test_csm_separation import SeparationTests
    p,s=SeparationTests().fixture()
    circuits={'1':dict(powered=a,failed=failed_a,delay_s=.05),'2':dict(powered=b,failed=failed_b,delay_s=.03)}
    return p,CsmSeparation(s.cm,distance_m=s.distance,delay_s=s.delay,impulse_n_s=s.impulse,provenance='Explicit engineering fault case',circuits=circuits)

class CircuitTests(unittest.TestCase):
    def test_all_power_failure_combinations(self):
        for a,b,fa,fb in itertools.product((False,True),repeat=4):
            p,s=configured(a,b,fa,fb);s.command(p,1);s.command(p,2)
            for n in range(1,5):p=s.propagate(p,[],n*20,1000.)
            healthy=(a and not fa) or (b and not fb)
            self.assertEqual(s.released is not None,healthy,(a,b,fa,fb))
            if healthy:self.assertAlmostEqual(s.record['seconds'],.03 if b and not fb else .05)
            else:self.assertIsNotNone(p.sps)
    def test_backup_after_failed_primary_and_duplicate_idempotence(self):
        p,s=configured(failed_a=True);s.command(p);s.command(p)
        self.assertEqual(len(s.circuit_events),1);self.assertIsNone(s.due)
        p=s.propagate(p,[],20,1000.);s.command(p,2)
        p=s.propagate(p,[],40,1000.);self.assertIsNone(s.released)
        p=s.propagate(p,[],60,1000.);self.assertAlmostEqual(s.record['seconds'],.05)
        self.assertEqual(s.record['command']['circuit'],2)
    def test_invalid_configuration_and_active_propulsion(self):
        p,s=configured();p.words[5]=1
        with self.assertRaises(ValueError):s.command(p)
        self.assertEqual(s.circuit_events,[]);self.assertEqual(s.fired,set())
        for bad in ({}, {'1':{},'2':{}}):
            with self.assertRaises(ValueError):CsmSeparation(s.cm,distance_m=3,delay_s=.05,impulse_n_s=300,provenance='test',circuits=bad)
    def test_failed_boundary_rolls_back_release(self):
        p,s=configured();s.command(p,2);before=p.snapshot()
        with self.assertRaises(ValueError):s.propagate(p,[dict(sequence=99,cycle=55,address=5,value=0)],60,1000.)
        self.assertEqual(p.snapshot(),before);self.assertIsNone(s.released);self.assertIsNotNone(s.fault)

if __name__=='__main__':unittest.main()

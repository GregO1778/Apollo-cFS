"""Independent power/failure and conservation checks for LVDC staging contacts."""
import copy
import itertools
import unittest
from saturn_propulsion import SaturnPropulsion, bench_configuration
from saturn_propulsion_acceptance import advance_to


def configuration():
    c = bench_configuration()
    for name in ('SIC', 'SII'):
        c['stages'][name]['separation_power'] = dict(
            circuits={str(i):dict(powered=True, failed=False, delay_s=.015+i*.005) for i in (1,2)},
            response=dict(threshold=.6, discharge_tau_s=.02,
                          provenance='Package 2 engineering estimate; normalized firing energy, not flight calibration'))
    return c


def command(p, address, mask=0o2000000):
    cycle = p.cycle+1 if p.cycle >= 0 else 0
    advance_to(p, cycle*168/2048000)
    p.consume(dict(stage_mask=mask, address=address, cycle=cycle, sequence=p.sequence+1))


class SeparationPowerTests(unittest.TestCase):
    def test_all_redundant_power_and_failure_combinations(self):
        for powered1, failed1, powered2, failed2 in itertools.product((False, True), repeat=4):
            with self.subTest(states=(powered1, failed1, powered2, failed2)):
                c=configuration(); circuits=c['stages']['SIC']['separation_power']['circuits']
                for i,powered,failed in ((1,powered1,failed1),(2,powered2,failed2)):
                    circuits[str(i)].update(powered=powered, failed=failed)
                p=SaturnPropulsion(c)
                for address in (0o143,0o156,0o157,0o122): command(p,address)
                initial=p.initial_mass
                advance_to(p,.1)
                expected=(powered1 and not failed1) or (powered2 and not failed2)
                self.assertEqual(not p.stages['SIC']['attached'],expected)
                self.assertAlmostEqual(p.mass+p.released_mass,initial)
                self.assertEqual(sum(e['kind']=='separated' for e in p.events),int(expected))
                self.assertEqual(p.stages['SII']['starts'],0)

    def test_loss_and_recovery_preserve_charge_and_latched_command(self):
        c=configuration(); c['stages']['SIC']['separation_power']['circuits']['2']['failed']=True
        p=SaturnPropulsion(c)
        command(p,0o143); command(p,0o157)
        advance_to(p,.01)
        p.set_separation_power('SIC',1,False)
        self.assertIsNone(p.stages['SIC']['separation_due'])
        advance_to(p,.05)
        self.assertTrue(p.stages['SIC']['attached'])
        charge=p.separation_power['SIC'].channels['1']['charge']
        self.assertGreater(charge,0)
        p.set_separation_power('SIC',1,True)
        due=p.stages['SIC']['separation_due']
        self.assertGreater(due,.05); self.assertLess(due,.07)
        advance_to(p,due-1e-7); self.assertTrue(p.stages['SIC']['attached'])
        advance_to(p,due); self.assertFalse(p.stages['SIC']['attached'])
        with self.assertRaises(ValueError):p.set_separation_power('SIC',1,False)

    def test_unarmed_and_powered_engine_interlocks_remain(self):
        p=SaturnPropulsion(configuration())
        with self.assertRaises(ValueError):command(p,0o157)
        self.assertIsNone(p.separation_power['SIC'].channels['1']['commanded_at'])
        p=SaturnPropulsion(configuration());p.ground_ignite();command(p,0o143)
        with self.assertRaises(ValueError):command(p,0o157)
        self.assertTrue(p.stages['SIC']['attached'])

    def test_unknown_configuration_rejected(self):
        c=configuration();c['stages']['SIVB']['separation_power']=copy.deepcopy(c['stages']['SIC']['separation_power'])
        with self.assertRaises(ValueError):SaturnPropulsion(c)

if __name__=='__main__': unittest.main()


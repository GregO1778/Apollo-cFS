import json
from pathlib import Path
import unittest
from as512_sii_depletion import configure
from saturn_propulsion import SaturnPropulsion

ROOT = Path(__file__).resolve().parents[1]


class SiiDepletionTests(unittest.TestCase):
    def advance_to(self, p, seconds):
        while p.seconds < seconds - 1e-12:
            p.advance(min(seconds, p.seconds + .02), ambient_pressure_pa=0.,
                      longitudinal_specific_acceleration_m_s2=0.)

    def model(self):
        source = json.loads((ROOT / 'scenarios/as512-estimate-v11/vehicle_config.json').read_text())
        configured, report = configure(source)
        self.assertNotIn('level_cutoff', source['propulsion']['stages']['SII'])
        return SaturnPropulsion(configured['propulsion']), report

    def test_original_enable_delayed_contact_retains_reserves_and_finite_tail(self):
        p, report = self.model()
        s = p.stages['SII']
        s['mixture'].mode = 'low'
        s['mixture'].low_fraction = 1.
        s['starts'] = 1
        s['commands'] = [True] * 5
        s['fractions'] = [1.] * 5
        center = s['config']['center_engine_index']
        s['commands'][center] = False
        s['fractions'][center] = 0.
        s['oxidizer'] = report['estimated_threshold_kg']
        p.initial_mass = p.mass  # Component bench starts near depletion.
        self.advance_to(p, .02)
        self.assertIsNone(s['level_cutoff_due'])
        p._command('SII', 0o142)
        self.advance_to(p, .04)
        due = s['level_cutoff_due']
        self.assertAlmostEqual(due, 1.54)
        self.advance_to(p, due - .001)
        self.assertTrue(any(s['commands']))
        self.advance_to(p, due)
        self.assertFalse(any(s['commands']))
        self.assertGreater(max(s['fractions']), .9)
        # Two 20 ms pre-trigger samples consume a bounded quantity. A delay
        # accidentally doubled, or tank/below-tank confusion, fails this check.
        self.assertAlmostEqual(s['oxidizer'], 1402., delta=report['assumed_lox_flow_kg_s'] * .041)
        self.assertEqual(s['shutdowns'][-1]['reason'], 'level_sensor')
        self.advance_to(p, due + 1.)
        self.assertGreater(s['oxidizer'], 0.)
        self.assertTrue(s['engine_out_sent'])
        self.assertEqual(sum(e['kind'] == 'level_cutoff' and e['stage'] == 'SII' for e in p.events), 1)

    def test_estimate_provenance_and_duplicate_rejection(self):
        source = json.loads((ROOT / 'scenarios/as512-estimate-v11/vehicle_config.json').read_text())
        c, report = configure(source)
        self.assertFalse(report['historical_sensor_calibration_verified'])
        self.assertFalse(report['reference_trajectory_used'])
        self.assertEqual(c['propulsion']['stages']['SII']['level_cutoff']['delay_s'], 1.5)
        with self.assertRaises(ValueError):
            configure(c)


if __name__ == '__main__':
    unittest.main()

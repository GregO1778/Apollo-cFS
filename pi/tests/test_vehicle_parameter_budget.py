import json
from pathlib import Path
import unittest
from vehicle_parameter_budget import extrema,lm_properties,thrust,gear,saturn


class BudgetTests(unittest.TestCase):
    def test_between_knots(self):
        r=extrema([1.,1.,3.])
        self.assertEqual(r,dict(minimum=.75,maximum=3.,max_slope=6.))
        for bad in ([0.,1.],[0.,1.,float('nan')],[0.,True,2.]):
            with self.assertRaises(ValueError):
                extrema(bad)

    def test_lm(self):
        r=lm_properties()
        self.assertGreater(min(r['minimum_tensor_margins_kg_m2']),0)
        self.assertLess(max(r['roundoff'].values()),1e-9)

    def test_impulse_and_fuel(self):
        for trial in thrust():
            lower,upper=trial['flow_integral_kg']
            for item in trial['tests']:
                self.assertLess(item['impulse_error_ns'],1e-7)
                self.assertTrue(lower<=item['fuel_kg']<=upper)

    def test_descent_gear(self):
        for trial in gear():
            self.assertGreater(trial['stroke_margin_m'],0.)
            err=[x['maximum_sample_error_m'] for x in trial['runs']]
            self.assertLess(err[-1],err[0])

    def test_v17(self):
        p=Path(__file__).resolve().parents[1]/'scenarios/as512-estimate-v17/vehicle_config.json'
        r=saturn(json.loads(p.read_bytes()))
        self.assertAlmostEqual(r['total_kg'],2961858)
        self.assertLess(r['com_error_m'],1e-10)
        self.assertLess(r['inertia_error_kg_m2'],1e-5)
        self.assertLess(r['gravity_difference_m_s2']['10'],1e-7)
        self.assertLess(r['density_midpoint_error_kg_m3'],1e-10)

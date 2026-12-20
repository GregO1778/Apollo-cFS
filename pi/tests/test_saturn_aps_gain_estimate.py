import math
import unittest
import json,copy
from pathlib import Path
from saturn_aps_gain_estimate import critical_rate_gain,estimate,balanced_gains


class GainEstimateTests(unittest.TestCase):
    def test_critical_damping_of_independent_linear_plant(self):
        inertia=100.;torque=10.;threshold=.1
        kd=critical_rate_gain(inertia,torque,threshold)
        stiffness=torque/threshold;damping=stiffness*kd
        self.assertAlmostEqual(damping*damping-4*inertia*stiffness,0.)
        self.assertAlmostEqual(critical_rate_gain(4*inertia,torque,threshold),2*kd)
        self.assertAlmostEqual(critical_rate_gain(inertia,4*torque,threshold),kd/2)

    def test_invalid_physical_parameters_rejected(self):
        for bad in (0,-1,float('nan'),float('inf'),True):
            with self.assertRaises(ValueError):critical_rate_gain(bad,1,.1)

    def test_inventory_corners_do_not_mutate_configuration_or_fit_flight(self):
        c=json.loads((Path(__file__).resolve().parents[1]/'scenarios/as512-estimate-v13/vehicle_config.json').read_text())
        before=copy.deepcopy(c);r=estimate(c)
        self.assertEqual(c,before);self.assertFalse(r['historical_calibration'])
        self.assertEqual([x['propellant_fraction'] for x in r['inventory_corners']],[1.,0.])
        for i in range(3):
            self.assertEqual(r['rate_gain_s'][i],max(x['rate_gain_s'][i] for x in r['inventory_corners']))
        self.assertLess(r['rate_gain_s'][0],r['rate_gain_s'][1])

    def test_balanced_axes_have_equal_linear_frequency(self):
        c=json.loads((Path(__file__).resolve().parents[1]/'scenarios/as512-estimate-v13/vehicle_config.json').read_text())
        r=balanced_gains(c);full=r['derivation']['inventory_corners'][0]
        frequency=[full['restoring_torque_nm'][i]*r['attitude_gain'][i]/full['inertia'][i][i] for i in range(3)]
        self.assertAlmostEqual(frequency[0],frequency[1]);self.assertAlmostEqual(frequency[0],frequency[2])
        self.assertFalse(r['historical_calibration'])

from pathlib import Path
import unittest
import math
from apollo17_transfer import load, origin_state, validate_rotation, lunar_frame, coast
from ephemeris_gravity import EphemerisGravity


class Transfer(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.ep=load(Path(__file__).resolve().parents[1]/'references/apollo17-transfer-v1')

    def test_origin_knots_and_derivatives(self):
        moon=self.ep['bodies'][0]
        for r in moon['records']:
            p,v,a=origin_state(moon,r['seconds'])
            self.assertLess(math.dist(p,r['position_m']),1.e-5)
            self.assertLess(math.dist(v,r['velocity_m_s']),1.e-8)
        for t in (-19981,2000000,float('nan')):
            with self.assertRaises(ValueError):
                origin_state(moon,t)

    def test_reverse_translation(self):
        field=lunar_frame(dict(mu_m3_s2=398603200000000.),self.ep)
        for t in [0,11566,309910,432000]:
            r,v,a=origin_state(self.ep['bodies'][0],t)
            pos,vel,acc=origin_state(field.ephemeris['bodies'][0],t)
            for x,y in zip(r+v+a,pos+vel+acc):
                self.assertEqual(x,-y)

    def test_bad_transforms_and_order(self):
        with self.assertRaises(ValueError):
            validate_rotation([[1,0,0],[0,1,0],[0,0,-1]])
        with self.assertRaises(ValueError):
            lunar_frame({},dict(self.ep,bodies=self.ep['bodies'][::-1]))

    def test_no_failed_run_promotion(self):
        with self.assertRaises(ValueError):
            coast(dict(passed=False),self.ep,30)

    def test_surface_stop_is_diagnostic_only(self):
        import json
        from unittest.mock import patch
        r=json.loads((Path(__file__).resolve().parents[1]/'validation/as512-v17-linux-native.json').read_bytes())
        radius=r['configuration']['radius_m']
        r['plant'].update(position_m=[radius+100,0.,0.],velocity_m_s=[-100.,0.,0.])
        with patch('apollo17_transfer.assess',return_value={'passed':True}):
            with self.assertRaisesRegex(ValueError,'Surface reached'):
                coast(r,self.ep,5)
            x=coast(r,self.ep,5,stop_at_surface=True)
            self.assertEqual(x['surface'],'earth')
            self.assertFalse(x['completed'] or x['controlled_arrival'])
            self.assertAlmostEqual(x['end']['earth_distance_m'],radius,places=5)
            self.assertLess(x['end']['range_s']-x['start']['range_s'],1)

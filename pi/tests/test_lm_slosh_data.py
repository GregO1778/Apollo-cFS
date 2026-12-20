import math,unittest
from lm_slosh_data import sample,fixed_fill_model

class SourceSloshTests(unittest.TestCase):
    def test_source_midpoint_and_tank_axes(self):
        s=sample('descent',.5,.6477)
        self.assertEqual([m['mass_kg'] for m in s['tanks']],[328.4,328.4,523.4,523.4])
        self.assertAlmostEqual(s['frequency_rad_s'],1.33)
        self.assertEqual(s['tanks'][2]['attachment_station_m'],[4.0674-.155,0,1.3716])
        self.assertFalse(s['damping_units_resolved'])
    def test_linear_interpolation_and_frequency_scaling(self):
        s=sample('ascent',.45,.62738*4)
        self.assertAlmostEqual(s['tanks'][0]['mass_kg'],(389+432.2)/2)
        self.assertAlmostEqual(s['frequency_rad_s'],(1.18+1.22))
        self.assertAlmostEqual(s['tanks'][1]['attachment_station_m'][1],-1.8099)
        self.assertEqual(sample('descent',.02,0)['printed_damping_value'],.1)
    def test_full_and_empty_modes_vanish_and_no_extrapolation(self):
        for f in (0,1):self.assertTrue(all(t['mass_kg']==0 for t in sample('ascent',f,1)['tanks']))
        for f in (-.001,1.001,float('nan')):
            with self.assertRaises(ValueError):sample('ascent',f,1)
        with self.assertRaises(ValueError):sample('descent',.5,-1)
    def test_all_interior_fills_have_physical_carriers(self):
        for stage in ('descent','ascent'):
            for i in range(1,100):
                model=fixed_fill_model(stage,i/100,2,damping_ratio=.005)
                a=model.acceleration([0,0,0],[0,0,0],[0,0,0])
                self.assertEqual(a['acceleration_body_m_s2'],[0.,0.,0.])

if __name__=='__main__':unittest.main()

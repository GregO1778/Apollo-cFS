import copy,math,unittest
from landing_barostat import LandingBarostat
from cm_entry_environment import pressure,estimated_configuration
from cm_earth_landing import EarthLanding,configuration,FT
from cm_entry_configuration import configuration as vehicle_configuration
from csm_rcs_vehicle import CsmRcsVehicle

def port():return dict(initial_pressure_pa=0.,time_constant_s=.05,bias_pa=0.,powered=True,stuck_pressure_pa=None,provenance='Deterministic pressure-port engineering fixture')

class BarostatTests(unittest.TestCase):
    def test_pressure_units_and_independent_lag(self):
        self.assertAlmostEqual(pressure(0,7000),101400.,delta=100.)
        p=LandingBarostat(port());p.advance(0,80000);p.advance(.1,80000)
        self.assertAlmostEqual(p.pressure,80000*(1-math.exp(-2)),places=9)
        self.assertTrue(p.reached(24000*FT))
    def test_pressure_drives_sequence_not_geometric_altitude(self):
        c=configuration();c['barostat']=port();e=EarthLanding(c)
        e.advance(0,100.,True,0);self.assertEqual(e.events,[])
        e.advance(1,10000.,True,100000.)
        self.assertEqual([v['name'] for v in e.events],['apex_cover_release','drogue_line_stretch','drogue_disconnect_pilot_deploy'])
        self.assertEqual(e.released_mass,130.)
    def test_faults_bias_and_invalid_clock(self):
        for k,value in (('powered',False),('stuck_pressure_pa',0.)):
            c=port();c[k]=value;p=LandingBarostat(c);p.advance(0,1e5);p.advance(1,1e5)
            self.assertFalse(p.reached(24000*FT))
        c=port();c['bias_pa']=1e5;p=LandingBarostat(c);p.advance(0,0)
        self.assertTrue(p.reached(10750*FT));before=p.snapshot()
        with self.assertRaises(ValueError):p.advance(-1,1e5)
        self.assertEqual(before,p.snapshot())
    def test_actual_vehicle_pressure_and_missing_input(self):
        c=vehicle_configuration();c['position_m']=[c['radius_m']+3000.,0.,0.];c['velocity_m_s']=[-10.,0.,0.]
        c['entry_environment']=estimated_configuration();c['entry_environment']['rotation_rad_s']=[0.,0.,0.]
        c['earth_landing']=configuration();c['earth_landing']['barostat']=port()
        p=CsmRcsVehicle(c);p.step(.02);self.assertEqual(p.earth_landing.events,[])
        for _ in range(20):p.step(.02)
        self.assertIsNotNone(p.earth_landing.main);self.assertEqual(len(p.released_landing_inventory),2)
        self.assertGreater(p.earth_landing.barostat.ambient,60000.)
        e=EarthLanding(c['earth_landing'])
        with self.assertRaises(ValueError):e.advance(0,100,True)

if __name__=='__main__':unittest.main()

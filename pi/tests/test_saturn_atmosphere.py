import copy
import unittest
from saturn_atmosphere import SaturnAtmosphere
from saturn_flight import SaturnFlight
from saturn_flight_fixture import configuration


def config():
    return dict(radius_m=1e6, angular_velocity_inertial_rad_s=[0,0,0],
                profile=[dict(altitude_m=h,density_kg_m3=1,wind_inertial_m_s=[0,0,0]) for h in (0,2e6)],
                stages={s:dict(drag_area_m2=2,center_body_m=[0,0,0]) for s in ('SIC','SII','SIVB')},
                provenance='Synthetic analytic test, not flight calibration')


class AtmosphereTests(unittest.TestCase):
    def test_analytic_drag_and_torque(self):
        c=config();c['stages']['SIC']['center_body_m']=[0,1,0]
        f,t=SaturnAtmosphere(c).wrench([2e6,0,0],[10,0,0],[1,0,0,0],[0,0,0],'SIC',[0,0,0])
        self.assertEqual(f,[-100,0,0]);self.assertEqual(t,[0,0,100])

    def test_rotating_air_zero_relative_motion(self):
        c=config();c['angular_velocity_inertial_rad_s']=[0,0,.001]
        f,t=SaturnAtmosphere(c).wrench([2e6,0,0],[0,2000,0],[1,0,0,0],[0,0,0],'SIC',[0,0,0])
        self.assertEqual(f,[0,0,0]);self.assertEqual(t,[0,0,0])

    def test_rotation_at_force_center(self):
        c=config();c['stages']['SIC']['center_body_m']=[0,1,0]
        f,t=SaturnAtmosphere(c).wrench([2e6,0,0],[0,0,0],[1,0,0,0],[0,0,0],'SIC',[0,0,2])
        self.assertEqual(f,[4,0,0]);self.assertEqual(t,[0,0,-4])

    def test_no_extrapolation(self):
        with self.assertRaisesRegex(ValueError,'coverage'):
            SaturnAtmosphere(config()).wrench([4e6,0,0],[0,0,0],[1,0,0,0],[0,0,0],'SIC',[0,0,0])

    def test_integrated_drag_reaches_navigation(self):
        c=configuration();c['atmosphere']=config()
        p=SaturnFlight(c);p.advance(.01)
        self.assertLess(p.specific_dv[1],0)
        self.assertLess(p.velocity[1],20)
        self.assertLess(p.force[1],0)

    def test_invalid_density_and_order(self):
        for change in ('density','order'):
            c=config()
            if change=='density':c['profile'][0]['density_kg_m3']=-1
            else:c['profile'].reverse()
            with self.assertRaises(ValueError):SaturnAtmosphere(c)

if __name__=='__main__':unittest.main()

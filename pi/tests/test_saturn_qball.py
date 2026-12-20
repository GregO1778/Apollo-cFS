import math
import unittest
from saturn_qball import QBall,estimate

class QBallTests(unittest.TestCase):
    def test_pressure_difference_and_low_dynamic_pressure(self):
        q=QBall(estimate());q.advance(.02,1.,[100.,10.,-20.],True)
        self.assertTrue(q.valid)
        self.assertAlmostEqual(q.dynamic_pressure,5250.)
        self.assertLess(q.differential[0],0);self.assertGreater(q.differential[1],0)
        q.advance(.04,0.,[100.,10.,-20.],True)
        self.assertFalse(q.valid);self.assertIsNone(q.differential)

    def test_original_power_off_and_failed_contact(self):
        for failed in (False,True):
            c=estimate();c['failed_power_off']=failed;q=QBall(c)
            q.advance(.02,1.,[100.,0.,0.],True);q.command(0o177,.02)
            self.assertEqual(q.powered,failed);self.assertEqual(q.valid,failed)
            q.advance(.04,1.,[100.,0.,0.],False)
            self.assertFalse(q.valid)

    def test_reverse_flow_is_not_valid_front_port_measurement(self):
        q=QBall(estimate());q.advance(.02,1.,[-100.,0.,0.],True)
        self.assertFalse(q.valid)

    def test_invalid_measurement_is_atomic(self):
        q=QBall(estimate());before=q.snapshot()
        with self.assertRaises(ValueError):q.advance(.02,-1.,[100.,0.,0.],True)
        self.assertEqual(q.snapshot(),before)

    def test_integrated_physical_air_and_selector(self):
        from saturn_flight import SaturnFlight
        from saturn_flight_fixture import configuration
        c=configuration();c['qball']=estimate();c['velocity_m_s']=[100.,0.,0.]
        c['atmosphere']=dict(radius_m=c['radius_m'],angular_velocity_inertial_rad_s=[0.,0.,0.],
            profile=[dict(altitude_m=h,density_kg_m3=1.,wind_inertial_m_s=[10.,0.,0.]) for h in (0.,2e6)],
            stages={s:dict(drag_area_m2=0.,center_body_m=[0.,0.,0.]) for s in ('SIC','SII','SIVB')},provenance='Synthetic wind sensor test')
        model=SaturnFlight(c);model.advance(168/2048000)
        self.assertTrue(model.qball.valid)
        self.assertAlmostEqual(model.qball.dynamic_pressure,4050.,places=3)
        model.consume_selector(dict(sequence=1,cycle=1,stage_mask=0o40000000,address=0o177))
        self.assertFalse(model.qball.powered)

    def test_missing_physical_atmosphere_rejected(self):
        from saturn_flight import SaturnFlight
        from saturn_flight_fixture import configuration
        c=configuration();c['qball']=estimate()
        with self.assertRaises(ValueError):SaturnFlight(c)

if __name__=='__main__':unittest.main()

import copy,unittest
from cm_water_response import WaterResponse,estimated_configuration

def fixture(speed=9.):return WaterResponse(dict(state_is_preimpact=True,mass_kg=5300.,downward_speed_m_s=speed,seconds=3000.),estimated_configuration())

class WaterTests(unittest.TestCase):
    def test_independent_static_buoyancy_and_drag_dissipation(self):
        p=fixture();draft=p.mass/(1025*10)
        buoy,drag=p.loads(-draft,0);self.assertAlmostEqual(buoy,p.mass*9.80665);self.assertEqual(drag,0.)
        for speed in (-9.,-1.,1.,9.):self.assertLess(p.loads(-draft,speed)[1]*speed,0.)
    def test_contact_energy_and_record_preservation(self):
        p=fixture();before=copy.deepcopy(p.contact)
        for _ in range(1000):p.advance(.02)
        self.assertEqual(before,p.contact);self.assertGreater(p.dissipated,0.)
        self.assertLess(abs(p.snapshot()['energy_balance_residual_j']),.01)
        self.assertGreater(p.peak_depth,p.snapshot()['equilibrium_draft_m'])
    def test_step_refinement_and_atomic_envelope_failure(self):
        a=fixture();b=fixture()
        for _ in range(50):a.advance(.02)
        for _ in range(100):b.advance(.01)
        self.assertAlmostEqual(a.height,b.height,places=12);self.assertAlmostEqual(a.velocity,b.velocity,places=12)
        a=fixture();a.config['max_depth_m']=.00001;before=a.snapshot()
        with self.assertRaises(ValueError):a.advance(.02)
        self.assertEqual(before,a.snapshot())
    def test_reject_nonfloating_and_noncontact_inputs(self):
        c=estimated_configuration();c['effective_height_m']=.01
        with self.assertRaises(ValueError):WaterResponse(fixture().contact,c)
        with self.assertRaises(ValueError):WaterResponse({},estimated_configuration())

if __name__=='__main__':unittest.main()

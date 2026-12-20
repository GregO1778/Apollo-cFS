import math,unittest
from lunar_environment import LunarEnvironment,MU,RADIUS
from csm_control_acceptance import configuration
from csm_rcs_vehicle import CsmRcsVehicle
from cm_lm_docking import CmLmDocking
from spacecraft_docking import DockingJoint,configuration as joint

class LmCentralBodyTests(unittest.TestCase):
    def earth(self):
        return dict(central_body='earth',position_m=[6678266.,0.,0.],velocity_m_s=[0.,7730.,0.],initial_state_basis='Synthetic Earth orbit interface test',rigid_body=dict(inertia_kg_m2=[[5000.,0.,0.],[0.,5000.,0.],[0.,0.,5000.]],external_body_torque_nm=[0.,0.,0.],thrust_lever_body_m=[0.,0.,0.],provenance='Estimated test inertia'))
    def test_lunar_default_unchanged(self):
        p=LunarEnvironment({});self.assertEqual(MU,p.gravity.mu);self.assertEqual(RADIUS,p.gravity.radius)
    def test_earth_gravity_surface_and_shared_boundary(self):
        lm=LunarEnvironment(self.earth());c=configuration();c.update(position_m=[6678166.,0.,0.],velocity_m_s=[0.,7730.,0.],mu_m3_s2=3.986032e14,radius_m=6378166.,gravity=None)
        cm=CsmRcsVehicle(c);plant=CmLmDocking(cm,lm,DockingJoint(joint()),'Synthetic shared Earth inertial frame')
        plant.step(.02,0o777777)
        self.assertAlmostEqual(cm.seconds,lm.seconds)
        self.assertTrue(-.19<lm.velocity[0]<-.17)
        self.assertGreater(lm.snapshot()['altitude_m'],299999.)
        self.assertEqual(6378166.,lm.gravity.radius)
    def test_invalid_body_or_state_rejected(self):
        for body in ('mars','',None):
            config=self.earth();config['central_body']=body
            with self.assertRaises(ValueError):LunarEnvironment(config)
        config=self.earth();config['position_m']=[6370000.,0.,0.]
        with self.assertRaises(ValueError):LunarEnvironment(config)

if __name__=='__main__':unittest.main()

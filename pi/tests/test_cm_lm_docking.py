import copy
import math
import unittest
from cm_lm_docking import CmLmDocking
from csm_rcs_vehicle import CsmRcsVehicle
from csm_control_acceptance import configuration as cm_config
from lunar_environment import MU,RADIUS
from spacecraft_docking import DockingJoint,configuration
from test_lm_docking_loads import lm


def coupled():
    b=lm();c=cm_config();c.pop('navigation');c['gravity']=None
    c.update(mu_m3_s2=MU,radius_m=RADIUS,position_m=[-5.309,0.,2000000.],
             velocity_m_s=[.1,0.,0.],computer_control_enabled=False)
    return CmLmDocking(CsmRcsVehicle(c),b,DockingJoint(configuration()),'Synthetic shared lunar inertial frame')


class CoupledDockingTests(unittest.TestCase):
    def test_capture_retraction_release_with_physical_lm(self):
        p=coupled();initial_lm=copy.deepcopy(p.lm)
        for _ in range(1000):
            signals=p.step(.02,0o777777)
            if p.joint.phase=='captured' and p.cm.seconds>1:p.joint.command_retract(p.cm.seconds)
        self.assertEqual(p.joint.phase,'hard_docked')
        self.assertTrue(all(p.joint.ring_latches))
        self.assertLess(abs(math.dist(p.cm.position,p.lm.position)-5.),.003)
        self.assertGreater(p.lm.velocity[0],initial_lm.velocity[0])
        self.assertNotEqual(p.lm.pipa[0].total,initial_lm.pipa[0].total)
        p.joint.release(p.cm.seconds);p.step(.02,0o777777)
        self.assertEqual(p.lm.external_wrench['force_inertial_n'],[0.,0.,0.])
        self.assertEqual(p.cm.seconds,p.lm.seconds)

    def test_sensor_input_failure_rolls_back_both_vehicles_and_joint(self):
        p=coupled();before=[x.snapshot() for x in (p.cm,p.lm,p.joint)]
        with self.assertRaises(ValueError):p.step(.02,-1)
        self.assertEqual(before,[x.snapshot() for x in (p.cm,p.lm,p.joint)])
        with self.assertRaises(ValueError):p.step(.02,0o777777)

    def test_reject_inconsistent_gravity_or_epoch(self):
        p=coupled();p.cm.gravity.mu*=2
        with self.assertRaisesRegex(ValueError,'gravity'):CmLmDocking(p.cm,p.lm,p.joint,'test')
        p=coupled();p.cm.seconds=.02
        with self.assertRaisesRegex(ValueError,'epoch'):CmLmDocking(p.cm,p.lm,p.joint,'test')

    def test_reject_fast_impact_without_mutation(self):
        p=coupled();p.cm.velocity[0]=1.;before=[x.snapshot() for x in (p.cm,p.lm,p.joint)]
        with self.assertRaises(ValueError):p.step(.02,0o777777)
        self.assertEqual(before,[x.snapshot() for x in (p.cm,p.lm,p.joint)])

    def test_distant_plane_crossing_is_not_contact(self):
        p=coupled();p.cm.position=[1000.,1000.,2000000.]
        p.step(.02,0o777777)
        self.assertEqual(p.joint.phase,'open');self.assertIsNone(p.fault)
        self.assertEqual(p.lm.external_wrench['force_inertial_n'],[0.,0.,0.])
        self.assertEqual(p.cm.seconds,p.lm.seconds)

    def test_near_bad_contact_remains_rejected(self):
        p=coupled();p.cm.position[1]=1.
        with self.assertRaisesRegex(ValueError,'envelope'):p.step(.02,0o777777)

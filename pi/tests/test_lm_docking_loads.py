"""Physical LM docking loads, including independent momentum/sensor checks."""
import copy
import math
import unittest
from lunar_environment import LunarEnvironment
from spacecraft_docking import DockingJoint,configuration
from test_spacecraft_docking import pair


def lm():
    return LunarEnvironment(dict(dry_mass_kg=5000.,fuel_kg=0.,
        position_m=[0.,0.,2000000.],velocity_m_s=[0.,0.,0.],initial_state_basis='Synthetic Moon-centered inertial fixture',
        rigid_body=dict(inertia_kg_m2=[[10000.,0.,0.],[0.,20000.,0.],[0.,0.,30000.]],
                        external_body_torque_nm=[0.,0.,0.],thrust_lever_body_m=[0.,0.,0.],
                        provenance='Synthetic docking load test')))


class LmDockingLoads(unittest.TestCase):
    def test_force_reaches_both_accelerometers(self):
        p=lm();baseline=copy.deepcopy(p)
        p.set_external_wrench([5000.,0.,0.],[0.,0.,0.])
        p.step(.02,0o777777);baseline.step(.02,0o777777)
        self.assertAlmostEqual(p.velocity[0]-baseline.velocity[0],.02,delta=1e-9)
        for meters,zero in ((p.pipa,baseline.pipa),(p.asa,baseline.asa)):
            self.assertAlmostEqual(float((meters[0].total+meters[0].remainder-zero[0].total-zero[0].remainder)*meters[0].quantum),.02,delta=1e-12)

    def test_torque_and_rotation_of_inertial_force(self):
        p=lm();p.set_external_wrench([0.,5000.,0.],[10000.,0.,0.])
        p.step(.02,0o777777)
        self.assertAlmostEqual(p.body.rate[0],.02,delta=1e-12)
        self.assertAlmostEqual(p.velocity[1],.02,delta=1e-9)
        self.assertAlmostEqual(p.velocity[2],-p.gravity.mu/2000000.**2*.02,delta=1e-9)
        self.assertEqual(p.seconds,.02)

    def test_invalid_wrench_is_atomic(self):
        p=lm();before=p.snapshot()
        with self.assertRaises(ValueError):p.set_external_wrench([1.,0.,0.],[math.nan,0.,0.])
        self.assertEqual(before,p.snapshot())
        with self.assertRaises(ValueError):LunarEnvironment({}).set_external_wrench([0.,0.,0.],[1.,0.,0.])

    def test_cm_lm_contact_applies_equal_opposite_impulse(self):
        a,_=pair();a.position[2]=2000000.;b=lm();b.position=[a.position[0]+5.309,a.position[1],a.position[2]]
        free=copy.deepcopy(b);joint=DockingJoint(configuration())
        aa,bb=joint.evaluate(a,b,.02)
        self.assertEqual(joint.phase,'captured')
        self.assertEqual([x+y for x,y in zip(aa[0],bb[0])],[0.,0.,0.])
        b.set_external_wrench(*bb);b.step(.02,0o777777);free.step(.02,0o777777)
        for i in range(3):
            self.assertAlmostEqual(5000.*(b.velocity[i]-free.velocity[i]),bb[0][i]*.02,delta=1e-6)
        self.assertEqual(b.snapshot()['external_wrench']['force_inertial_n'],bb[0])

    def test_release_removes_contact_load(self):
        a,_=pair();a.position[2]=2000000.;b=lm();b.position=[a.position[0]+5.309,a.position[1],a.position[2]]
        joint=DockingJoint(configuration());joint.evaluate(a,b,.02);joint.release(0.)
        aa,bb=joint.evaluate(a,b,.02);b.set_external_wrench(*bb)
        self.assertEqual(bb,([0.,0.,0.],[0.,0.,0.]))

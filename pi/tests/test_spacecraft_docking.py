import copy,math,unittest
from spacecraft_docking import DockingJoint,configuration
from csm_control_acceptance import configuration as spacecraft
from csm_rcs_vehicle import CsmRcsVehicle
from rigid_body import cross


def pair(speed=.1,gap=.009):
    c=spacecraft();c.pop('navigation');c['gravity']=None;c['mu_m3_s2']=1e-12
    c['position_m']=[0,0,c['radius_m']+100000];c['velocity_m_s']=[speed,0,0]
    c['computer_control_enabled']=False
    a=CsmRcsVehicle(c);c=copy.deepcopy(c);c['position_m'][0]=5.3+gap;c['velocity_m_s']=[0,0,0]
    c['dry_mass_kg']=5000.;b=CsmRcsVehicle(c)
    return a,b


class DockingTests(unittest.TestCase):
    def test_reject_fast_or_misaligned_contact(self):
        for speed,y in ((.5,0),(.1,.4)):
            a,b=pair(speed);b.position[1]=y;d=DockingJoint(configuration())
            with self.assertRaisesRegex(ValueError,'outside'):d.evaluate(a,b,.02)
            self.assertEqual(d.phase,'open')

    def test_force_and_total_moment_are_internal_at_offset_contact(self):
        a,b=pair();b.position[1]=.05;d=DockingJoint(configuration())
        aa,bb=d.evaluate(a,b,.02)
        self.assertEqual([x+y for x,y in zip(aa[0],bb[0])],[0,0,0])
        self.assertLess(math.hypot(*d.last['internal_moment_residual_nm']),1e-8)

    def test_capture_retract_hard_latch_and_release(self):
        a,b=pair();d=DockingJoint(configuration())
        masses=[a.dry+a.rcs.fuel,b.dry+b.rcs.fuel]
        momentum=[masses[0]*a.velocity[i]+masses[1]*b.velocity[i] for i in range(3)]
        for _ in range(850):
            aa,bb=d.evaluate(a,b,.02)
            a.set_external_wrench(*aa);b.set_external_wrench(*bb)
            a.step(.02);b.step(.02)
            if d.phase=='captured' and a.seconds>1:d.command_retract(a.seconds)
        self.assertEqual(d.phase,'hard_docked');self.assertTrue(all(d.ring_latches))
        self.assertLess(abs((b.position[0]-a.position[0])-5.),.003)
        self.assertLess(math.hypot(*[masses[0]*a.velocity[i]+masses[1]*b.velocity[i]-momentum[i] for i in range(3)]),1e-8)
        d.release(a.seconds);aa,bb=d.evaluate(a,b,.02);self.assertEqual(aa[0],[0,0,0]);self.assertEqual(bb[1],[0,0,0])

    def test_failed_ring_latch_does_not_report_hard_dock(self):
        a,b=pair();d=DockingJoint(configuration());d.latch_available[2]=False
        for _ in range(850):
            aa,bb=d.evaluate(a,b,.02);a.set_external_wrench(*aa);b.set_external_wrench(*bb)
            a.step(.02);b.step(.02)
            if d.phase=='captured':d.command_retract(a.seconds)
        self.assertEqual(d.phase,'retracting');self.assertFalse(all(d.ring_latches))

    def test_external_force_is_seen_by_physical_imu(self):
        c=spacecraft();p=CsmRcsVehicle(c);p.set_external_wrench([10000,0,0],[0,0,0]);p.step(.02)
        self.assertGreater(p.last_specific[0],.9)
        self.assertGreater(p.navigation.pipa[0]+float(p.navigation.remainders[0]),0)

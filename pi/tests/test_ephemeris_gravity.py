import copy,math,unittest
from ephemeris_gravity import EphemerisGravity
from gravity_field import GravityField
from csm_rcs_vehicle import CsmRcsVehicle
from csm_control_acceptance import configuration


def ephemeris():
    return dict(frame='Synthetic central-body inertial axes',epoch='Simulation seconds from declared initial epoch',provenance='Analytic moving-body verification fixture; not historical ephemeris',bodies=[dict(name='perturber',mu_m3_s2=1e16,records=[dict(seconds=t,position_m=[1e8,10000*t,0.],velocity_m_s=[0.,10000.,0.]) for t in (0.,100.)])])

class EphemerisGravityTests(unittest.TestCase):
    def test_hermite_and_differential_acceleration(self):
        g=EphemerisGravity(4e14,6e6,None,ephemeris()).at(25.)
        mu,r=next(g._bodies());self.assertEqual(r,[1e8,250000.,0.]);p=[7e6,2e6,1e6]
        base=GravityField(4e14,6e6).acceleration(p);d=[x-y for x,y in zip(r,p)]
        expected=[a+mu*(x/math.hypot(*d)**3-y/math.hypot(*r)**3) for a,x,y in zip(base,d,r)]
        for a,b in zip(g.acceleration(p),expected):self.assertAlmostEqual(a,b,places=13)
    def test_gradient_and_potential_derivatives(self):
        g=EphemerisGravity(4e14,6e6,None,ephemeris()).at(25);p=[7e6,2e6,1e6];h=10.;grad=g.gradient(p)
        for j in range(3):
            a=p[:];b=p[:];a[j]+=h;b[j]-=h
            self.assertAlmostEqual(-(g.potential(a)-g.potential(b))/(2*h),g.acceleration(p)[j],delta=2e-8)
            for i in range(3):self.assertAlmostEqual((g.acceleration(a)[i]-g.acceleration(b)[i])/(2*h),grad[i][j],delta=1e-15)
    def test_no_epoch_or_extrapolation_or_ambiguous_input(self):
        g=EphemerisGravity(4e14,6e6,None,ephemeris())
        with self.assertRaises(ValueError):g.acceleration([7e6,0,0])
        for t in (-1,101,float('nan'),True):
            with self.assertRaises(ValueError):g.at(t)
        e=ephemeris();e['bodies'][0]['records'][1]['seconds']=0
        with self.assertRaises(ValueError):EphemerisGravity(4e14,6e6,None,e)
    def test_moving_body_changes_vehicle_and_failed_coverage_is_atomic(self):
        c=configuration();a=CsmRcsVehicle(c);c['third_body_ephemeris']=ephemeris();b=CsmRcsVehicle(c)
        a.step(.02);b.step(.02);self.assertGreater(math.dist(a.velocity,b.velocity),1e-5)
        before=b.snapshot();b.seconds=100.;position=b.position[:]
        with self.assertRaises(ValueError):b.step(.02)
        self.assertEqual(b.position,position);self.assertEqual(b.seconds,100.)
        self.assertIsNone(b.gravity.epoch_seconds)
    def test_separation_retains_ephemeris_for_both_bodies(self):
        from test_csm_separation import SeparationTests
        p,s=SeparationTests().fixture();e=ephemeris();p.gravity=EphemerisGravity(p.gravity.mu,p.gravity.radius,p.gravity.config,e);p.config['third_body_ephemeris']=e
        s.command(p);p.step(.02);p.step(.02);cm=s.propagate(p,[],60,1000.)
        self.assertIsInstance(cm.gravity,EphemerisGravity);self.assertIsInstance(s.released.gravity,EphemerisGravity)
        self.assertEqual(cm.config['third_body_ephemeris'],e)
        self.assertAlmostEqual(cm.seconds,s.released.seconds)
        self.assertIsNone(p.gravity.epoch_seconds)

class LunarEphemerisTests(unittest.TestCase):
    def test_lm_motion_and_coverage_rollback(self):
        from test_lm_docking_loads import lm
        from lunar_environment import LunarEnvironment
        base=lm();c=copy.deepcopy(base.config);c['third_body_ephemeris']=ephemeris();p=LunarEnvironment(c)
        base.step(.02,0o777777);p.step(.02,0o777777)
        self.assertGreater(math.dist(p.velocity,base.velocity),1e-7)
        p.elapsed=100.;before=copy.deepcopy(p.snapshot())
        with self.assertRaises(ValueError):p.step(.02,0o777777)
        self.assertEqual(before,p.snapshot())

    def test_docking_rejects_different_tables_and_propagates_common_field(self):
        from test_cm_lm_docking import coupled
        from cm_lm_docking import CmLmDocking
        p=coupled();e=ephemeris()
        for body in (p.cm,p.lm):body.gravity=EphemerisGravity(body.gravity.mu,body.gravity.radius,body.gravity.config,e)
        p=CmLmDocking(p.cm,p.lm,p.joint,'Common synthetic ephemeris')
        p.step(.02,0o777777);self.assertEqual(p.cm.seconds,p.lm.seconds)
        bad=ephemeris();bad['bodies'][0]['mu_m3_s2']*=2
        p.lm.gravity=EphemerisGravity(p.lm.gravity.mu,p.lm.gravity.radius,p.lm.gravity.config,bad)
        with self.assertRaisesRegex(ValueError,'ephemeris'):CmLmDocking(p.cm,p.lm,p.joint,'mismatched tables')

    def test_free_radar_target_uses_moving_field(self):
        from radar_geometry import OrbitTarget
        from lunar_environment import MU,RADIUS
        p=[0.,0.,2e6];v=[100.,0.,0.]
        g=EphemerisGravity(MU,RADIUS,None,ephemeris())
        a=OrbitTarget(p,v,MU,RADIUS,g);b=OrbitTarget(p,v,MU,RADIUS)
        _,av=a.advance_to(.02);_,bv=b.advance_to(.02)
        self.assertGreater(math.dist(av,bv),1e-7)
        before=a.snapshot()
        self.assertEqual(before['gravity']['third_body_ephemeris'],ephemeris())
        with self.assertRaises(ValueError):a.advance_to(101.)
        self.assertEqual(before,a.snapshot())

if __name__=='__main__':unittest.main()


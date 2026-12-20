import copy, math, unittest
from saturn_flight_fixture import configuration
from saturn_flight import SaturnFlight
from saturn_pad import SaturnPad
from rigid_body import cross
from reference_frames import rotate


def fixture(ignition=.013,release=.057):
    c=configuration();c['velocity_m_s']=[0,0,0]
    c['pad']=dict(angular_velocity_inertial_rad_s=[0,0,0],ignition_seconds=ignition,release_seconds=release,liftoff_distance_m=.001,provenance='Synthetic rigid pad test')
    return c


class PadTests(unittest.TestCase):
    def test_hold_and_ignition_split_at_exact_time(self):
        p=SaturnFlight(fixture());p.advance(.02)
        self.assertEqual(p.propulsion.stages['SIC']['starts'],1)
        expected=5*1000*(.007-.1*(1-math.exp(-.007/.1)))
        self.assertAlmostEqual(p.propulsion.stages['SIC']['impulse'],expected)
        self.assertEqual(p.velocity,[0,0,0]);self.assertEqual(p.body.rate,[0,0,0])
        self.assertFalse(p.pad.liftoff)
        self.assertAlmostEqual(p.specific_dv[0],.02*.00025,delta=1e-12)

    def test_exact_ignition_boundary_applies_command_once(self):
        p=SaturnFlight(fixture());p.advance(.013)
        self.assertEqual(p.propulsion.stages['SIC']['starts'],1)
        self.assertEqual(p.propulsion.stages['SIC']['impulse'],0)
        p.advance(.02);self.assertEqual(p.propulsion.stages['SIC']['starts'],1)

    def test_unlit_support_enters_navigation(self):
        p=SaturnFlight(fixture(1,2));p.advance(.02)
        self.assertGreater(p.pad.force[0],0)
        self.assertEqual(p.position,[2e6,0,0]);self.assertAlmostEqual(p.specific_dv[0],.000005)

    def test_release_does_not_teleport_or_assert_liftoff(self):
        p=SaturnFlight(fixture())
        for t in (.02,.04,.057):p.advance(t)
        self.assertEqual(p.velocity,[0,0,0]);self.assertFalse(p.pad.liftoff)
        p.advance(.06);self.assertGreater(p.velocity[0],0);self.assertFalse(p.pad.liftoff)
        for i in range(4,16):p.advance(i*.02)
        self.assertTrue(p.pad.liftoff);self.assertGreater(p.pad.liftoff_seconds,.057)
        self.assertEqual(p.pad.force,[0,0,0])

    def test_rejected_staging_does_not_release_mass_while_held(self):
        p=SaturnFlight(fixture(1,2));p.propulsion.stages['SIC']['separation_due']=.01
        mass=p.properties['mass']
        with self.assertRaisesRegex(ValueError,'held on pad'):p.advance(.02)
        self.assertEqual(p.seconds,0);self.assertEqual(p.properties['mass'],mass)
        self.assertEqual(p.bodies,[]);self.assertIsNotNone(p.fault)

    def test_rotating_pad_matches_exact_rigid_motion(self):
        c=fixture(1,2);omega=[0,0,.001];c['pad']['angular_velocity_inertial_rad_s']=omega
        c['velocity_m_s']=cross(omega,c['position_m']);c['body_rate_rad_s']=omega
        p=SaturnFlight(c);p.advance(.02)
        self.assertAlmostEqual(p.position[0],2e6*math.cos(.00002),places=8)
        self.assertAlmostEqual(p.position[1],2e6*math.sin(.00002),places=8)
        self.assertEqual(p.velocity,cross(omega,p.position))
        self.assertAlmostEqual(p.pad.force[0]/p.properties['mass'],-2+.00025,places=6)

    def test_center_of_mass_shift_is_not_breakwire_displacement(self):
        c=fixture();p=SaturnFlight(c);pad=p.pad
        pos,vel,q,w=pad.state(.1,[100,0,0])
        pad.observe(.1,pos,q,[100,0,0]);self.assertFalse(pad.liftoff)

    def test_inconsistent_initial_motion_and_sequence_rejected(self):
        c=fixture();c['velocity_m_s']=[0,1,0]
        with self.assertRaisesRegex(ValueError,'rotating pad'):SaturnFlight(c)
        c=fixture();c['pad']['release_seconds']=0
        with self.assertRaises(ValueError):SaturnFlight(c)
        p=SaturnFlight(fixture())
        with self.assertRaisesRegex(ValueError,'ground sequence'):p.ground_ignite()

    def test_displacement_must_be_along_launch_axis(self):
        p=SaturnFlight(fixture());pos,_,q,_=p.pad.state(.1,p.properties['center'])
        pos[1]+=100;p.pad.observe(.1,pos,q,p.properties['center']);self.assertFalse(p.pad.liftoff)
        pos[0]+=.002;p.pad.observe(.1,pos,q,p.properties['center']);self.assertTrue(p.pad.liftoff)
        p.pad.observe(.2,pos,q,p.properties['center']);self.assertEqual(p.pad.liftoff_seconds,.1)

if __name__=='__main__':unittest.main()

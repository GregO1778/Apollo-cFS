import unittest
from cm_terminal_approach_policy import desired_velocity

class TerminalApproachPolicyTests(unittest.TestCase):
    def test_far_approach_is_bounded(self):
        r=desired_velocity([-1000.,100.,0.],[0,0,0],[0,0,0],[0,0,0])
        self.assertEqual([5.,-1.,0.],r['velocity_m_s']);self.assertFalse(r['corridor_acquired'])
    def test_acquisition_requires_low_lateral_motion(self):
        for position,velocity in (([-25.3,.2,0.],[0,0,0]),([-25.3,0,0],[0,.03,0])):
            r=desired_velocity(position,velocity,[0,0,0],[0,0,0]);self.assertFalse(r['corridor_acquired']);self.assertEqual(0.,r['velocity_m_s'][0])
        r=desired_velocity([-25.3,.05,0.],[0,0,0],[0,0,0],[0,0,0]);self.assertTrue(r['corridor_acquired']);self.assertEqual(.12,r['velocity_m_s'][0])
    def test_overshoot_recovers_to_standoff_before_contact(self):
        r=desired_velocity([10.,5.,0.],[0,0,0],[0,0,0],[0,0,0]);self.assertLess(r['velocity_m_s'][0],0.)
    def test_terminal_speed_and_resolution(self):
        r=desired_velocity([-6.,0,0],[0,0,0],[0,0,0],[0,0,0],True)
        self.assertEqual(.12,r['velocity_m_s'][0]);self.assertEqual(.02,r['step_s']);self.assertEqual(.005,r['deadband_m_s'])

if __name__=='__main__':unittest.main()

class OrientedPolicyTests(unittest.TestCase):
    def test_rotating_the_scene_preserves_corridor_and_velocity(self):
        import math
        from reference_frames import rotate
        from cm_terminal_approach_policy import oriented_velocity
        q=[math.sqrt(.5),0.,0.,math.sqrt(.5)]
        p=[-25.3,.05,0.];v=[0.,0.,0.]
        expected=desired_velocity(p,v,[0.,0.,0.],[0.,0.,0.])
        actual=oriented_velocity(rotate(q,p),rotate(q,v),[0.,0.,0.],[0.,0.,0.],q)
        self.assertEqual(expected['corridor_acquired'],actual['corridor_acquired'])
        for a,b in zip(rotate(q,expected['velocity_m_s']),actual['velocity_m_s']):self.assertAlmostEqual(a,b)
        self.assertAlmostEqual(expected['axial_gap_m'],actual['axial_gap_m'])
    def test_common_orbital_translation_does_not_change_port_solution(self):
        from cm_terminal_approach_policy import oriented_velocity
        r=oriented_velocity([1000.-25.3,2000.,0.],[10.,20.,0.],[1000.,2000.,0.],[10.,20.,0.],[1.,0.,0.,0.])
        self.assertEqual(r['velocity_m_s'],[10.12,20.,0.]);self.assertTrue(r['corridor_acquired'])

class MovingPortPolicyTests(unittest.TestCase):
    def test_stationary_port_coordinates_include_rigid_rotation_velocity(self):
        from cm_terminal_approach_policy import oriented_velocity
        # r=(-25.3,0,0), omega=(0,0,.01): a stationary port-frame
        # point carries -0.253 m/s transverse velocity in inertial axes.
        r=oriented_velocity([-25.3,0.,0.],[0.,-.253,0.],[0.,0.,0.],[0.,0.,0.],[1.,0.,0.,0.],target_rate_body_rad_s=[0.,0.,.01])
        self.assertTrue(r['corridor_acquired']);self.assertAlmostEqual(r['velocity_m_s'][0],.12);self.assertAlmostEqual(r['velocity_m_s'][1],-.253)
        self.assertEqual(r['port_carried_velocity_body_m_s'],[0.,-.253,0.])
    def test_far_wrong_side_does_not_use_close_capture_sampling(self):
        r=desired_velocity([1000.,500.,0.],[0.,0.,0.],[0.,0.,0.],[0.,0.,0.])
        self.assertEqual(r['step_s'],.2);self.assertEqual(r['deadband_m_s'],.03)
        self.assertLess(r['velocity_m_s'][0],0.)
    def test_small_contact_error_has_fine_control_without_changing_capture_speed(self):
        r=desired_velocity([-6.,0.,0.],[.12,0.,0.],[0.,0.,0.],[0.,0.,0.],True)
        self.assertEqual(r['step_s'],.02);self.assertEqual(r['deadband_m_s'],.005);self.assertEqual(r['velocity_m_s'],[.12,0.,0.])

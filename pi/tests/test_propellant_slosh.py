import math,unittest
from propellant_slosh import PropellantSlosh

def model(**kw):
    mode=dict(mass_kg=2.,attachment_m=[0,0,0],frequency_rad_s=3.,damping_ratio=0.,displacement_m=[.1,0],velocity_m_s=[0,0]);mode.update(kw)
    return PropellantSlosh(10.,[[20,0,0],[0,20,0],[0,0,20]],[mode])

class SloshMechanicsTests(unittest.TestCase):
    def test_internal_spring_conserves_linear_momentum(self):
        s=model();a=s.acceleration([0,0,0],[0,0,0],[0,0,0])
        carrier=a['acceleration_body_m_s2'][1];relative=a['relative_acceleration_m_s2'][0][0]
        self.assertAlmostEqual(carrier,.225)
        self.assertAlmostEqual(relative,-1.125)
        self.assertAlmostEqual(10*carrier+2*relative,0.)
    def test_free_liquid_does_not_increase_transverse_carrier_mass(self):
        s=model(frequency_rad_s=0.,displacement_m=[0,0]);a=s.acceleration([0,0,0],[0,8,0],[0,0,0])
        self.assertAlmostEqual(a['acceleration_body_m_s2'][1],1.)
        self.assertAlmostEqual(a['relative_acceleration_m_s2'][0][0],-1.)
    def test_axial_acceleration_carries_liquid(self):
        a=model().acceleration([0,0,0],[10,0,0],[0,0,0])
        # Displaced liquid shifts COM and also produces angular acceleration.
        centered=model(displacement_m=[0,0]).acceleration([0,0,0],[10,0,0],[0,0,0])
        self.assertAlmostEqual(centered['acceleration_body_m_s2'][0],1.)
        self.assertEqual(centered['relative_acceleration_m_s2'],[[0.,0.]])
        self.assertNotEqual(a['angular_acceleration_rad_s2'][2],0.)
    def test_spring_force_has_equal_opposite_moment(self):
        s=model(attachment_m=[1,0,0]);a=s.acceleration([0,0,0],[0,0,0],[0,0,0])
        # Angular momentum about the initial reference: I*alpha + r x m*qdd.
        alpha=a['angular_acceleration_rad_s2'][2];ay=a['acceleration_body_m_s2'][1]
        ax=a['acceleration_body_m_s2'][0];qy=a['relative_acceleration_m_s2'][0][0]
        self.assertAlmostEqual(20.02*alpha-.2*ax+2*qy,0.)
        self.assertAlmostEqual(10*ay+2*qy,0.)
    def test_energy_includes_liquid_motion(self):
        self.assertAlmostEqual(model().energy([0,0,0],[0,0,0]),.09)
        self.assertAlmostEqual(model(displacement_m=[0,0],velocity_m_s=[1,0]).energy([0,0,0],[0,0,0]),1.)
    def test_nonphysical_carrier_rejected(self):
        with self.assertRaises(ValueError):model(attachment_m=[10,0,0])
        with self.assertRaises(ValueError):model(mass_kg=10.)
        with self.assertRaises(ValueError):model(damping_ratio=float('nan'))
    def test_coupled_oscillation_matches_reduced_mass_solution(self):
        s=model();state=dict(position_m=[0,0,0],velocity_m_s=[0,0,0],body_to_inertial=[1,0,0,0],body_rate_rad_s=[0,0,0])
        for _ in range(500):
            state=s.step(.002,state['position_m'],state['velocity_m_s'],state['body_to_inertial'],state['body_rate_rad_s'],[0,0,0],[0,0,0])
        q=.1*math.cos(3*math.sqrt(10/8))
        self.assertAlmostEqual(s.modes[0]['displacement_m'][0],q,places=10)
        self.assertAlmostEqual(state['position_m'][1]+s.center_offset()[1],.02,places=10)
        self.assertAlmostEqual(s.energy(state['velocity_m_s'],state['body_rate_rad_s']),.09,places=10)
    def test_rotating_displaced_tank_conserves_energy(self):
        from reference_frames import inverse,rotate
        s=model(attachment_m=[.5,.3,.1],displacement_m=[.04,-.02],velocity_m_s=[.02,.01])
        state=dict(position_m=[0,0,0],velocity_m_s=[.3,-.1,.2],body_to_inertial=[1,0,0,0],body_rate_rad_s=[.2,.3,-.1])
        initial=s.energy(state['velocity_m_s'],state['body_rate_rad_s'])
        for _ in range(500):
            state=s.step(.002,state['position_m'],state['velocity_m_s'],state['body_to_inertial'],state['body_rate_rad_s'],[0,0,0],[0,0,0])
        final=s.energy(rotate(inverse(state['body_to_inertial']),state['velocity_m_s']),state['body_rate_rad_s'])
        self.assertAlmostEqual(final,initial,places=9)

if __name__=='__main__':unittest.main()

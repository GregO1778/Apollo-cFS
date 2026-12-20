import copy
import math
import unittest
from cm_entry_environment import CmEntryEnvironment, density, convective_heat_flux, estimated_configuration
from cm_entry_configuration import configuration
from csm_rcs_vehicle import CsmRcsVehicle
from rigid_body import dot


class EnvironmentTests(unittest.TestCase):
    def fixture(self):
        c=estimated_configuration(); c['rotation_rad_s']=[0.,0.,0.]
        return CmEntryEnvironment(c)

    def test_published_heating_example_and_density(self):
        self.assertAlmostEqual(convective_heat_flux(3.1459e-4,3535.,1.)/1e4,13.6,delta=.1)
        self.assertAlmostEqual(density(0.,7000.),1.2266,delta=.002)
        self.assertAlmostEqual(density(39000.,7000.)/density(32000.,7000.),math.exp(-1.),places=13)
        self.assertGreater(density(60000.,7000.),density(120000.,7000.))

    def test_drag_dissipates_air_relative_energy_and_roll_reverses_lift(self):
        e=self.fixture();p=[0.,0.,-6438166.];v=[10000.,0.,0.]
        a=e.evaluate(p,v,[0.,0.,1.,0.],[0.,0.,0.],6378166.)
        b=e.evaluate(p,v,[0.,0.,0.,1.],[0.,0.,0.],6378166.)
        self.assertLess(dot(a['force_inertial_n'],v),0.)
        self.assertAlmostEqual(a['force_inertial_n'][0],b['force_inertial_n'][0])
        self.assertAlmostEqual(a['force_inertial_n'][2],-b['force_inertial_n'][2])
        self.assertAlmostEqual(abs(a['force_inertial_n'][2]/a['force_inertial_n'][0]),.27)

    def test_corotating_air_has_no_forces_or_heating(self):
        e=CmEntryEnvironment(estimated_configuration());r=6400000.
        a=e.evaluate([r,0,0],[0,r*e.config['rotation_rad_s'][2],0],[1,0,0,0],[0,0,0],6378166.)
        self.assertEqual(a['force_inertial_n'],[0.,0.,0.])
        self.assertEqual(a['convective_heat_flux_w_m2'],0.)

    def test_rotation_damping_removes_rotational_energy(self):
        e=self.fixture();e.config['pitch_stiffness_per_rad']=0.;e.config['yaw_stiffness_per_rad']=0.
        rates=[.1,-.2,.3]
        a=e.evaluate([0,0,-6438166.],[10000,0,0],[1,0,0,0],rates,6378166.)
        self.assertLess(dot(a['torque_body_nm'],rates),0.)

    def test_forces_reach_vehicle_and_physical_pipa(self):
        c=configuration();c['position_m']=[0.,0.,-6438166.];c['velocity_m_s']=[10000.,0.,0.]
        c['entry_environment']=estimated_configuration()
        c['entry_environment']['pitch_stiffness_per_rad']=0.
        c['entry_environment']['yaw_stiffness_per_rad']=0.
        p=CsmRcsVehicle(c);p.step(.02)
        self.assertLess(p.last_specific[0],0.)
        self.assertLess(p.navigation.pipa[0]+float(p.navigation.remainders[0]),0.)
        self.assertGreater(p.snapshot()['entry_environment']['convective_heat_load_j_m2'],0.)
        self.assertEqual(p.rcs.burned,0.)

    def test_refinement_converges_and_disabled_environment_stays_absent(self):
        c=configuration();c.pop('navigation');c['position_m']=[0.,0.,-6438166.];c['velocity_m_s']=[10000.,0.,0.]
        c['entry_environment']=estimated_configuration()
        for key in ('pitch_stiffness_per_rad','yaw_stiffness_per_rad','rate_damping_s'):c['entry_environment'][key]=0.
        outputs=[]
        for dt in (.02,.01,.005):
            p=CsmRcsVehicle(c)
            for _ in range(round(1/dt)):p.step(dt)
            outputs.append(p.velocity)
        coarse=math.dist(outputs[0],outputs[1]);fine=math.dist(outputs[1],outputs[2])
        self.assertLess(fine,coarse*.6)
        self.assertLess(coarse,.01)
        del c['entry_environment'];self.assertNotIn('entry_environment',CsmRcsVehicle(c).snapshot())

    def test_invalid_configuration_rejected(self):
        for key,value in [('area_m2',0),('density_multiplier',-1),('lift_drag',float('nan'))]:
            c=estimated_configuration();c[key]=value
            with self.assertRaises(ValueError):CmEntryEnvironment(c)
        with self.assertRaises(ValueError):density(-1,7000.)

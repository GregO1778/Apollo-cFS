import math,unittest
from cm_terminal_braking import braking_input
from csm_rcs_configuration import QUAD_ROLL_RAD
from reference_frames import rotate

class BrakingTests(unittest.TestCase):
    def test_axial_braking_opposes_velocity(self):
        p=braking_input([10,0,0],[0,0,0],[1,0,0,0])
        self.assertEqual(0o37777&~0o200,p['channel31'])
        self.assertEqual(10,p['relative_speed_m_s'])
    def test_cruise_band_ignores_small_lateral_corrections_but_restores_final_band(self):
        from csm_rcs_configuration import QUAD_ROLL_RAD
        quad=[math.cos(QUAD_ROLL_RAD/2),math.sin(QUAD_ROLL_RAD/2),0.,0.]
        fast=braking_input([0.,0.,0.],rotate(quad,[70.,.5,0.]),[1.,0.,0.,0.])
        self.assertEqual(1.,fast['active_deadband_m_s']);self.assertEqual(0o37777&~0o100,fast['channel31'])
        slow=braking_input([0.,0.,0.],rotate(quad,[.6,.5,0.]),[1.,0.,0.,0.])
        self.assertEqual(.05,slow['active_deadband_m_s']);self.assertEqual(0o37777&~0o100&~0o400,slow['channel31'])

    def test_rotated_frame_and_quad_axes(self):
        body=[math.cos(.4),0,math.sin(.4),0]
        quad=[math.cos(QUAD_ROLL_RAD/2),math.sin(QUAD_ROLL_RAD/2),0,0]
        for axis,contact in (([0,2,0],0o400),([0,0,2],0o2000)):
            desired=rotate(body,rotate(quad,axis))
            self.assertEqual(0o37777&~contact,braking_input([0,0,0],desired,body)['channel31'])
    def test_no_input_inside_band_and_invalid_observation(self):
        self.assertEqual(0o37777,braking_input([.04,0,0],[0,0,0],[1,0,0,0])['channel31'])
        for v in ([float('nan'),0,0],[0,0],['1',0,0]):
            with self.assertRaises(ValueError):braking_input(v,[0,0,0],[1,0,0,0])
        with self.assertRaises(ValueError):braking_input([0,0,0],[0,0,0],[2,0,0,0])

class BrakingInhibitionTests(unittest.TestCase):
    def test_invalid_mode_and_reserve_inhibit_and_release_contacts(self):
        from types import SimpleNamespace
        from cm_terminal_braking import execute
        for program,fuel in (('40',100.),('00',49.),('00',50.1)):
            inputs=[];steps=[]
            computer=SimpleNamespace(status=lambda:{'dsky':{'program':program}},lib=SimpleNamespace(cpu_input=lambda channel,word:inputs.append((channel,word))))
            vehicle=SimpleNamespace(seconds=0.,rcs=SimpleNamespace(fuel=fuel,jets=[dict(thrust_n=444.822,isp_s=290.)]),position=[1.,0.,0.],velocity=[10.,0.,0.],body=SimpleNamespace(attitude=[1.,0.,0.,0.]),fault=None,sps=SimpleNamespace(command=False))
            result=execute(computer,vehicle,lambda t:steps.append(t),lambda t:dict(position_m=[0.,0.,0.],velocity_m_s=[0.,0.,0.]))
            self.assertFalse(result['passed']);self.assertIsNotNone(result['error'])
            self.assertEqual([],steps);self.assertEqual([(0o31,0o37777)],inputs)

class NeutralCoastTests(unittest.TestCase):
    def test_settling_is_measured_and_excessive_drift_fails(self):
        from types import SimpleNamespace
        from cm_terminal_braking import execute
        from cm_terminal_braking_evidence import verify_contacts
        for drift,expected in ((.1,True),(.4,False)):
            contacts=[0o37777]
            computer=SimpleNamespace(status=lambda:{'dsky':{'program':'00'}},lib=SimpleNamespace(cpu_input=lambda channel,word:contacts.__setitem__(0,word)))
            vehicle=SimpleNamespace(seconds=0.,rcs=SimpleNamespace(fuel=100.,jets=[dict(thrust_n=444.822,isp_s=290.)]),position=[1.,0.,0.],velocity=[.3,0.,0.],body=SimpleNamespace(attitude=[1.,0.,0.,0.]),fault=None,sps=SimpleNamespace(command=False))
            def advance(dt):
                vehicle.seconds+=dt
                if contacts[0]!=0o37777:
                    vehicle.velocity=[0.,0.,0.];vehicle.rcs.fuel-=.1
                else:vehicle.velocity[0]+=drift*dt
            result=execute(computer,vehicle,advance,lambda t:dict(position_m=[0.,0.,0.],velocity_m_s=[0.,0.,0.]))
            self.assertEqual(expected,result['passed'],result)
            self.assertEqual(5,sum(r['phase']=='settling' for r in result['rows']))
            self.assertTrue(verify_contacts(result['rows']))
            self.assertEqual(0o37777,contacts[0])

class TransferEnvelopeTests(unittest.TestCase):
    def test_invalid_lead_is_rejected_before_starting_original_engine(self):
        from cm_rendezvous_acceptance import run
        for lead in (0,-.001,.006,float('nan'),True):
            with self.assertRaises(ValueError):run(target_lead_rad=lead)

if __name__=='__main__':unittest.main()

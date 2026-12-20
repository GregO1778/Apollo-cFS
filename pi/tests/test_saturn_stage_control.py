import copy
import math
import unittest
from saturn_stage_control import SaturnStageControl,engine_wrench
from tests.test_saturn_fcc import configuration


def config():
    c=configuration()
    for axis in c['banks']['SIC'].values():axis.update(attitude_gain=2.,rate_gain_s=4.,attitude_sections=[],rate_sections=[])
    a=dict(time_constant_s=.01,rate_limit_rad_s=.5,angle_limit_rad=.1,initial_rad=0.,provenance='Synthetic actuator')
    return dict(inertia_kg_m2=[[20.,0,0],[0,100.,0],[0,0,100.]],body_to_inertial=[math.cos(.015),0,math.sin(.015),0],
                body_rate_rad_s=[0,0,0],fcc=c,engines=[dict(location_body_m=[-1.,0,0],engine_to_body=[1.,0,0,0],
                allocation=[[0,1,0],[0,0,1]],pitch_actuator=a,yaw_actuator=a)],
                rate_matrix=[[1.,0,0],[0,1.,0],[0,0,1.]],rate_bias_rad_s=[0,0,0],provenance='Synthetic single-stage control rig')


def feedback(plant,cycle,angles):
    for port,angle in zip((0o152,0o146,0o156),angles):
        count=round(angle/math.radians(.06))
        if abs(count)>255:raise ValueError('Test ladder range exceeded')
        plant.consume(dict(address=port,value=abs(count)|(256 if count<0 else 0),cycle=cycle,sequence=plant.ladder.sequence+1))


class SaturnStageTests(unittest.TestCase):
    def test_engine_frame_and_lever_arm(self):
        f,t=engine_wrench([-2,0,0],[1,0,0,0],.01,0,100)
        self.assertAlmostEqual(math.hypot(*f),100,places=12)
        self.assertEqual(t[0],0);self.assertAlmostEqual(t[1],-200*math.sin(.01));self.assertEqual(t[2],0)
        f,t=engine_wrench([-2,0,0],[1,0,0,0],0,.02,100)
        self.assertAlmostEqual(t[2],-200*math.sin(.02))
        f,t=engine_wrench([0,2,0],[1,0,0,0],.01,0,100)
        self.assertAlmostEqual(t[0],-200*math.sin(.01))

    def test_closed_pitch_feedback_settles_rotating_body(self):
        p=SaturnStageControl(config());cycles=240;dt=cycles*168/2048000
        initial=.03
        for i in range(1500):
            angle=2*math.atan2(p.body.attitude[2],p.body.attitude[0])
            feedback(p,i*cycles,[0,angle,0]);p.step(dt,[100.])
        final=abs(2*math.atan2(p.body.attitude[2],p.body.attitude[0]))
        self.assertLess(final,.0007);self.assertLess(abs(p.body.rate[1]),.0001)
        self.assertLess(final,initial/40)
        self.assertAlmostEqual(p.body.rate[0],0);self.assertAlmostEqual(p.body.rate[2],0)
        self.assertFalse(p.snapshot()['as512_calibration_verified'])

    def test_invalid_powered_initialization_and_frame_time_do_not_advance(self):
        p=SaturnStageControl(config());before=p.snapshot()
        with self.assertRaises(ValueError):p.step(.02,[100])
        self.assertEqual(p.snapshot(),before)
        with self.assertRaises(ValueError):p.consume(dict(address=0o152,value=0,cycle=1,sequence=1))
        self.assertEqual(p.snapshot(),before)
        feedback(p,0,[0,0,0]);before=p.snapshot()
        with self.assertRaises(ValueError):p.step(.02,[-1])
        self.assertEqual(p.snapshot(),before)

    def test_missing_wire_frame_latches_control_fault(self):
        p=SaturnStageControl(config());feedback(p,0,[0,0,0]);before=p.body.snapshot()
        with self.assertRaises(ValueError):p.consume(dict(address=0o146,value=0,cycle=0,sequence=5))
        self.assertTrue(p.fault)
        with self.assertRaises(ValueError):p.step(.02,[100])
        self.assertEqual(p.body.snapshot(),before)

    def test_unpowered_initialization_and_rotation_transform(self):
        p=SaturnStageControl(config());p.step(168/2048000,[0])
        self.assertEqual(p.last_force,[0,0,0])
        feedback(p,1,[0,0,0]);p.step(.01,[100])
        out=p.snapshot()
        self.assertGreater(abs(out['force_inertial_n'][2]),2.)
        self.assertAlmostEqual(out['force_body_n'][2],0.)

    def test_asymmetric_thrust_produces_roll_torque(self):
        c=config();c['engines'][0]['location_body_m']=[-1,1,0]
        p=SaturnStageControl(c);feedback(p,0,[0,.02,0]);p.step(.02,[100])
        self.assertLess(p.last_torque[0],0)
        self.assertLess(p.body.rate[0],0)


if __name__=='__main__':unittest.main()

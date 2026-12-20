import math
import unittest
from reference_frames import AttitudeCduLink, advance, multiply, gimbal_angles
from lunar_environment import LunarEnvironment


def axis_q(axis,angle):
    rate=[0,0,0];rate[axis]=angle
    return advance([1,0,0,0],rate,1)


class AttitudeCduTests(unittest.TestCase):
    def states(self,link):
        return ({'channel12':0,'cdu':[n%32768 for n in link.counts]},
                {'angle_inputs':[(link.counts[i]*4)&0o377774 for i in (1,0,2)]})
    def test_gimbal_order_and_global_frame_invariance(self):
        angles=[.3,-.2,.1]
        body=multiply(multiply(axis_q(1,angles[1]),axis_q(2,angles[2])),axis_q(0,angles[0]))
        stable=axis_q(2,.8)
        for b,s in ((body,[1,0,0,0]),(multiply(stable,body),stable)):
            for actual,expected in zip(gimbal_angles(b,s),angles):self.assertAlmostEqual(actual,expected)
    def test_each_axis_signed_pulses_and_fraction_retention(self):
        for axis in range(3):
            for sign in (-1,1):
                link=AttitudeCduLink()
                for i in range(1,21):
                    b=axis_q(axis,sign*i*.25*link.quantum)
                    changes=link.plan(b,[1,0,0,0],*self.states(link));link.commit(changes)
                self.assertEqual(link.counts[axis],sign*5)
                self.assertEqual(link.pulses[axis],5)
    def test_full_turn_wrap_produces_one_pulse(self):
        link=AttitudeCduLink();link.counts=[32767,0,0]
        self.assertEqual(link.plan([1,0,0,0],[1,0,0,0],*self.states(link)),[1,0,0])
    def test_zero_holds_then_recovers_signed_angles_after_confirmed_drain(self):
        link=AttitudeCduLink();lm,ags=self.states(link);lm['channel12']=0o20
        self.assertEqual(link.plan(axis_q(0,.1),[1,0,0,0],lm,ags),[0,0,0])
        for sign in (-1,1):
            link=AttitudeCduLink();link.reset();body=axis_q(0,sign*4*link.quantum)
            lm,ags=self.states(link);lm['channel12']=0o20
            self.assertEqual(link.plan(body,[1,0,0,0],lm,ags,1),[0,0,0])
            for i in range(4):
                changes=link.plan(body,[1,0,0,0],*self.states(link),2+i*.02)
                self.assertEqual(changes,[sign,0,0]);link.commit(changes)
                self.assertTrue(link.reacquiring)
            self.assertEqual(link.plan(body,[1,0,0,0],*self.states(link),2.08),[0,0,0])
            self.assertFalse(link.reacquiring);self.assertEqual(link.recoveries,1)
            self.assertAlmostEqual(link.last_recovery_seconds,.08)
    def test_recovery_timeout_missing_time_and_regressed_time_stop(self):
        link=AttitudeCduLink();link.reset();body=axis_q(0,.3)
        with self.assertRaisesRegex(ValueError,'time required'):link.plan(body,[1,0,0,0],*self.states(link))
        link.plan(body,[1,0,0,0],*self.states(link),1)
        with self.assertRaisesRegex(ValueError,'Monotonic'):link.plan(body,[1,0,0,0],*self.states(link),.9)
        with self.assertRaisesRegex(ValueError,'deadline'):link.plan(body,[1,0,0,0],*self.states(link),21.02)
    def test_repeated_reset_restarts_recovery_without_claiming_completion(self):
        link=AttitudeCduLink();link.reset();body=axis_q(0,4*link.quantum)
        link.commit(link.plan(body,[1,0,0,0],*self.states(link),1))
        link.reset()
        self.assertEqual(link.counts,[0,0,0]);self.assertEqual(link.resets,2)
        self.assertEqual(link.recoveries,0)
        self.assertEqual(link.plan(body,[1,0,0,0],*self.states(link),25),[1,0,0])
    def test_divergence_rate_and_gimbal_envelope_rejected(self):
        link=AttitudeCduLink();lm,ags=self.states(link);ags['angle_inputs'][1]=4
        with self.assertRaisesRegex(ValueError,'diverged'):link.plan([1,0,0,0],[1,0,0,0],lm,ags)
        with self.assertRaisesRegex(ValueError,'one pulse'):link.plan(axis_q(0,.01),[1,0,0,0],*self.states(link))
        with self.assertRaisesRegex(ValueError,'Middle gimbal'):gimbal_angles(axis_q(2,math.radians(61)),[1,0,0,0])
    def test_delayed_rotation_respects_partial_interval(self):
        model=LunarEnvironment({'body_rate_rad_s':[.1,0,0],'body_rate_start_s':.03})
        model.step(.02,0o777777);self.assertEqual(model.attitude,[1,0,0,0])
        model.step(.02,0o777777)
        self.assertAlmostEqual(gimbal_angles(model.attitude,model.stable)[0],.001)
        for value in (True,float('nan'),-1):
            with self.assertRaises(ValueError):LunarEnvironment({'body_rate_start_s':value})


if __name__=='__main__':unittest.main()

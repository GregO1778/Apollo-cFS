import math
import unittest
from imu_coarse_servo import ImuCoarseServo
from reference_frames import gimbal_angles, multiply


class CoarseServoTests(unittest.TestCase):
    def servo(self):
        s=ImuCoarseServo(dict(rate_rad_s=.2,lag_s=.05,provenance='Explicit engineering estimate'))
        s.consume(0o12,0o50)
        return s

    def test_sign_magnitude_bursts_and_four_cdu_counts_per_pulse(self):
        for axis in range(3):
            for sign in (-1,1):
                s=self.servo();s.consume(0o174+axis,100|(0o40000 if sign<0 else 0))
                q=[1,0,0,0]
                for _ in range(100):q=s.step(.02,[1,0,0,0],q)
                angles=gimbal_angles([1,0,0,0],q)
                for i,a in enumerate(angles):self.assertAlmostEqual(a,sign*100*s.quantum if i==axis else 0,places=12)
        with self.assertRaises(ValueError):self.servo().consume(0o174,0o77777)

    def test_rate_limit_then_exponential_settling_is_partition_independent(self):
        a=self.servo();b=self.servo()
        for s in (a,b):s.consume(0o174,192)
        q=a.step(.5,[1,0,0,0],[1,0,0,0]);r=[1,0,0,0]
        for _ in range(50):r=b.step(.01,[1,0,0,0],r)
        for x,y in zip(q,r):self.assertAlmostEqual(x,y,places=12)
        self.assertLessEqual(abs(a.moved[0]),.2*.5)
        self.assertGreater(abs(a.error[0]),0)

    def test_disable_clears_error_and_inhibited_commands_do_not_move_platform(self):
        s=self.servo();s.consume(0o174,10);s.consume(0o12,0)
        self.assertEqual(s.error,[0,0,0]);s.consume(0o174,10)
        self.assertEqual(s.step(.02,[1,0,0,0],[1,0,0,0]),[1,0,0,0])
        s.consume(0o12,0o70);s.consume(0o174,10);self.assertEqual(s.error,[0,0,0])

    def test_rotated_vehicle_uses_gimbal_axes_and_does_not_reorient_vehicle(self):
        s=self.servo();body=[math.cos(.2),0,math.sin(.2),0]
        stable=body[:];s.consume(0o174,100);s.consume(0o175,0o40000|50)
        for _ in range(150):stable=s.step(.02,body,stable)
        a=gimbal_angles(body,stable)
        self.assertAlmostEqual(a[0],100*s.quantum,places=12)
        self.assertAlmostEqual(a[1],-50*s.quantum,places=12)
        self.assertAlmostEqual(a[2],0,places=12)

if __name__=='__main__':unittest.main()

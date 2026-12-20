import copy,math,unittest
from lunar_environment import LunarEnvironment
from lm_flight_coupling import propagate_outputs
from reference_frames import gimbal_angles
from test_cm_lm_docking import coupled
from test_cm_lm_wire_coupling import frame,state

CONFIG=dict(rate_rad_s=.2,lag_s=.05,provenance='Documented test engineering estimate; not flight calibration')

def plant():
    p=coupled();c=copy.deepcopy(p.lm.config);c['imu_coarse_servo']=CONFIG
    p.lm=LunarEnvironment(c);p.cm.position[0]=-100.
    return p

class LmCoarseCouplingTests(unittest.TestCase):
    def test_cycle_timed_command_moves_only_platform_and_returns_four_counts_per_pulse(self):
        p=plant();before=p.lm.attitude[:]
        frames=[frame(1,0,0o12,0o50),frame(2,10,0o174,50),frame(3,10,0o175,0o40000|25)]
        result=p.propagate([],frames,state(),0,20,1000)
        self.assertEqual(p.lm.imu_coarse_servo.commanded,[50,-25,0])
        self.assertLessEqual(abs(p.lm.imu_coarse_servo.moved[0]),.002+1e-15)
        for i in range(1,150):result=p.propagate([],[],result['output_state'],i*20,(i+1)*20,1000)
        angles=gimbal_angles(p.lm.attitude,p.lm.stable)
        self.assertAlmostEqual(angles[0],200*2*math.pi/32768,places=10)
        self.assertAlmostEqual(angles[1],-100*2*math.pi/32768,places=10)
        self.assertEqual(p.lm.attitude,before)

    def test_disable_at_mid_boundary_clears_demand_and_stops_servo(self):
        p=plant();p.propagate([],[frame(1,0,0o12,0o50),frame(2,0,0o174,100),frame(3,10,0o12,0)],state(),0,20,1000)
        self.assertEqual(p.lm.imu_coarse_servo.error,[0,0,0])
        self.assertAlmostEqual(p.lm.imu_coarse_servo.moved[0],.002)
        stable=p.lm.stable[:];p.propagate([],[],state(),20,40,1000)
        self.assertEqual(stable,p.lm.stable)

    def test_oversized_burst_rolls_back_entire_paired_boundary(self):
        p=plant();before=[x.snapshot() for x in (p.cm,p.lm,p.joint)]
        with self.assertRaisesRegex(ValueError,'envelope'):
            p.propagate([],[frame(1,0,0o12,0o50),frame(2,10,0o174,193)],state(),0,20,1000)
        self.assertEqual(before,[x.snapshot() for x in (p.cm,p.lm,p.joint)])

    def test_standalone_and_paired_platform_paths_agree(self):
        p=plant();lm=copy.deepcopy(p.lm);frames=[frame(1,0,0o12,0o50),frame(2,7,0o176,30)]
        p.propagate([],frames,state(),0,20,1000)
        propagate_outputs(lm,state(),frames,0,20,1000)
        for a,b in zip(p.lm.stable,lm.stable):self.assertAlmostEqual(a,b,places=14)
        self.assertEqual(p.lm.imu_coarse_servo.commanded,lm.imu_coarse_servo.commanded)

if __name__=='__main__':unittest.main()

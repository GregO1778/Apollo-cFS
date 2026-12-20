import copy
import math
import unittest
from imu_fine_torquer import ImuFineTorquer
from reference_frames import advance, rotate, gimbal_angles
from lunar_environment import LunarEnvironment, PulseMeter
from lm_flight_coupling import propagate_outputs


def config():
    return dict(radians_per_pulse=[2*math.pi/2**21]*3,
                provenance='Synthetic ideal quantum; not instrument calibration')


def pulse(axis, sign=1):
    return 0o4000 | ((axis+1)<<12) | (0o40000 if sign<0 else 0) | 1


class FineTorquerTests(unittest.TestCase):
    def test_each_axis_and_sign_changes_platform_not_body(self):
        for axis in range(3):
            for sign in (-1,1):
                t=ImuFineTorquer(config());q=t.apply([1,0,0,0],pulse(axis,sign))
                self.assertAlmostEqual(q[axis+1],math.sin(sign*t.quantum[axis]/2),places=16)
                self.assertEqual(t.pulses[axis],sign)
                self.assertEqual(t.absolute_pulses[axis],1)
                self.assertAlmostEqual(gimbal_angles([1,0,0,0],q)[axis],-sign*t.quantum[axis])

    def test_rotations_use_moving_stable_axes_and_do_not_commute(self):
        t=ImuFineTorquer(config());initial=advance([1,0,0,0],[0,0,1],math.pi/2)
        q=t.apply(initial,pulse(0));v=rotate(q,[0,0,1]);a=t.quantum[0]
        self.assertAlmostEqual(v[0],math.sin(a),places=15)
        self.assertAlmostEqual(v[1],0,places=15)
        self.assertAlmostEqual(v[2],math.cos(a),places=15)
        xy=t.apply(t.apply([1,0,0,0],pulse(0)),pulse(1))
        yx=t.apply(t.apply([1,0,0,0],pulse(1)),pulse(0))
        self.assertGreater(xy[3],0);self.assertLess(yx[3],0)

    def test_invalid_word_or_batched_output_cannot_mutate(self):
        t=ImuFineTorquer(config());before=t.snapshot()
        for word in (True,-1,0o100000,1,0o4001,0o10001,pulse(0)+1):
            with self.subTest(word=word),self.assertRaises(ValueError):t.apply([1,0,0,0],word)
            self.assertEqual(t.snapshot(),before)
        self.assertEqual(t.apply([1,0,0,0],0),[1,0,0,0])

    def test_output_edges_apply_in_time_order_and_invalid_later_word_is_atomic(self):
        m=LunarEnvironment(dict(imu_fine_torquer=config()))
        frames=[dict(address=0o177,value=pulse(0),cycle=5),dict(address=0o177,value=pulse(1),cycle=15)]
        before=copy.deepcopy(m.snapshot())
        with self.assertRaises(ValueError):
            propagate_outputs(m,{},frames+[dict(address=0o177,value=pulse(2)+1,cycle=19)],0,20,1000)
        self.assertEqual(m.snapshot(),before)
        body=m.attitude[:]
        propagate_outputs(m,dict(channel11=0,channel30=0),frames,0,20,1000)
        self.assertEqual(m.attitude,body)
        self.assertEqual(m.imu_fine_torquer.pulses,[1,1,0])
        self.assertGreater(m.stable[3],0)
        self.assertAlmostEqual(m.elapsed,.02)

    def test_coarse_output_is_explicitly_rejected_in_fine_only_plant(self):
        m=LunarEnvironment(dict(imu_fine_torquer=config()));before=copy.deepcopy(m.snapshot())
        with self.assertRaisesRegex(ValueError,'Coarse'):
            propagate_outputs(m,{},[dict(address=0o174,value=1,cycle=5)],0,20,1000)
        self.assertEqual(m.snapshot(),before)

    def test_torque_changes_pipa_axes_only_after_the_output_edge(self):
        # A finer test counter resolves this single-pulse projection; it is
        # explicitly not a replacement for the real LM 0.01 m/s PIPA quantum.
        models=[]
        for cycle in (0,10,20):
            m=LunarEnvironment(dict(armed=True,main_engine_control='pgns',imu_fine_torquer=config()))
            m.pipa=[PulseMeter(1e-12) for _ in range(3)]
            result=propagate_outputs(m,dict(channel30=0,channel11=0o10000),
                [dict(address=0o177,value=pulse(0),cycle=cycle)],0,20,1000)
            models.append((m,result))
        # Positive X platform rotation projects inertial +Z thrust onto +Y.
        self.assertGreater(models[0][1]['pipa'][1],0)
        self.assertAlmostEqual(models[0][1]['pipa'][1],2*models[1][1]['pipa'][1],delta=3)
        self.assertEqual(models[2][1]['pipa'][1],0)
        for m,_ in models:
            self.assertEqual(m.attitude,[1,0,0,0])
            self.assertEqual(m.imu_fine_torquer.pulses,[1,0,0])

    def test_boundary_only_drivers_reject_configuration_before_io(self):
        from cfs_vehicle import run,vehicle_slice
        from original_fleet import OriginalFleet
        from unittest.mock import Mock
        configuration=dict(imu_fine_torquer=config())
        bridge=Mock();model=LunarEnvironment(configuration)
        with self.assertRaisesRegex(ValueError,'cycle-timed'):run(.02,configuration)
        with self.assertRaisesRegex(ValueError,'cycle-timed'):vehicle_slice(bridge,model,1)
        self.assertEqual(bridge.mock_calls,[])
        fleet=OriginalFleet()
        try:
            fleet.sessions={'Luminary210':Mock()}
            with self.assertRaisesRegex(ValueError,'cycle-timed'):
                fleet.command(dict(command='connect_vehicle',configuration=configuration))
            self.assertIsNone(fleet.vehicle)
        finally:
            fleet.sessions={};fleet.close()


if __name__=='__main__':unittest.main()

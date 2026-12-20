import copy,math,unittest
from radar_antenna_control import RadarAntennaControl
from antenna_gimbal import AntennaGimbal
from reference_frames import advance,rotate
from antenna_acquisition import AntennaAcquisition
from category_d_acceptance import configuration
from procedure_schedule import VehicleProcedure

def control():
    return dict(rate_deg_s_per_count=[.02,.02],rate_time_constant_s=[.02,.02],
                resolver_sign=[1,1],resolver_zero_deg=[0,0],
                resolver_rate_counts_s=6400,provenance="Synthetic rate calibration")

def state(error=(0,0),angles=(0,0),zero=False,enabled=True,auto=False):
    return dict(channel12=int(zero)+2*enabled+(0o20000 if auto else 0),
                radar=dict(cdu=dict(error_counts=list(error),angles=list(angles),zero=zero,enabled=enabled)))

def gimbal():
    c=configuration()["radar"]["rendezvous_acquisition"]["gimbal"]
    c["mount_to_body"]=[1,0,0,0]
    return AntennaGimbal(c)

class RadarControlTests(unittest.TestCase):
    def test_persistent_rate_and_enable_gating(self):
        c=RadarAntennaControl(control());c.bind(state((100,-50)))
        self.assertEqual(c.rates(),[2.,-1.])
        self.assertEqual(c.rates(),[2.,-1.])
        c.bind(state((100,-50),zero=True))
        self.assertEqual(c.rates(),[0.,0.])
        c.bind(state((100,-50),enabled=False))
        self.assertEqual(c.rates(),[0.,0.])

    def test_resolver_rate_limit_wrap_and_zero(self):
        c=RadarAntennaControl(control());c.bind(state(angles=(32760,8)))
        self.assertEqual(c.feedback(0,[0,0]),[0,0])
        self.assertEqual(c.feedback(.02,[0,0]),[8,-8])
        c.bind(state());self.assertEqual(c.feedback(.04,[60,-60]),[128,-128])
        c.bind(state(zero=True));self.assertEqual(c.feedback(.06,[60,-60]),[0,0])
        c.bind(state());self.assertEqual(c.feedback(.08,[60,-60]),[128,-128])
        self.assertEqual(c.feedback(.08,[60,-60]),[0,0])

    def test_one_agc_cycle_rounding_is_bounded(self):
        dt=1707/(1024000/12)
        c=RadarAntennaControl(control());c.bind(state());c.feedback(0,[60,60])
        self.assertEqual(c.feedback(dt,[60,60]),[128,128])
        with self.assertRaises(ValueError):c.feedback(dt+.0201,[60,60])
        g=gimbal();g.step_rate(dt,[2,-1],[0,0,0],[.02,.02])
        with self.assertRaises(ValueError):g.step_rate(.0201,[2,-1],[0,0,0],[.02,.02])

    def test_fractional_delivery_budget(self):
        c=RadarAntennaControl(control());c.bind(state())
        c.feedback(0,[60,60]);sent=0
        for n in range(1,21):sent+=c.feedback(n*.001,[60,60])[0]
        self.assertEqual(sent,128)

    def test_telemetry_and_configuration_fail_explicitly(self):
        c=RadarAntennaControl(control())
        with self.assertRaises(ValueError):c.bind({})
        bad=state();bad["channel12"]=0
        with self.assertRaises(ValueError):c.bind(bad)
        c.bind(state());c.feedback(1,[0,0])
        for t in (float("nan"),0,2):
            with self.assertRaises(ValueError):c.feedback(t,[0,0])
        bad=control();bad["resolver_sign"]=[True,1]
        with self.assertRaises(ValueError):RadarAntennaControl(bad)

    def test_rate_command_moves_without_target_knowledge(self):
        g=gimbal()
        for _ in range(100):g.step_rate(.02,[2,-1],[0,0,0],[.02,.02])
        self.assertAlmostEqual(g.rate[0],2,places=8)
        self.assertAlmostEqual(g.rate[1],-1,places=8)
        self.assertGreater(g.angles[0],3.9);self.assertLess(g.angles[1],-1.9)

    def test_stabilization_compensates_vehicle_rotation(self):
        g=gimbal();g.rate[0]=-2.;q=[1,0,0,0];w=[0,math.radians(2),0]
        for _ in range(100):
            g.step_rate(.02,[0,0],w,[.002,.002]);q=advance(q,w,.02)
        inertial=rotate(q,g.direction())
        self.assertLess(abs(math.degrees(math.atan2(inertial[0],inertial[2]))),.01)
        self.assertLess(g.angles[0],-3.9)

    def test_mechanical_stop_is_preserved(self):
        g=gimbal()
        for _ in range(300):g.step_rate(.02,[100,100],[0,0,0],[.002,.002])
        self.assertLessEqual(g.angles[0],80);self.assertLessEqual(g.angles[1],60)
        self.assertTrue(g.at_stop[1])

    def test_lgc_auto_enable_required_for_acquisition(self):
        cfg=configuration()["radar"]["rendezvous_acquisition"]
        cfg["lgc_control"]=control()
        a=AntennaAcquisition(cfg);a.control.bind(state())
        for i in range(5):self.assertFalse(a.update(i*.02,[1,0,0],1000,True,0,[0,0,0]))
        self.assertAlmostEqual(a.gimbal.angles[0],0)
        a.control.bind(state(auto=True))
        for i in range(5,12):good=a.update(i*.02,[1,0,0],1000,True,0,[0,0,0])
        self.assertTrue(good)

    def test_no_hidden_target_chasing_in_designate_mode(self):
        cfg=configuration()["radar"]["rendezvous_acquisition"];cfg["lgc_control"]=control()
        a=AntennaAcquisition(cfg);a.control.bind(state())
        for i in range(20):a.update(i*.02,[0,1,0],1000,True,0,[0,0,0])
        self.assertEqual(a.gimbal.angles,[0.,0.])

    def test_automatic_resolver_owns_manual_counter_paths(self):
        for action,value in (("pulse",1),("radar_resolver",12)):
            p=dict(name="conflict",duration=.02,events=[dict(at=0,computer="LM",action=action,address=0o35,value=value)],
                   checks=[dict(at=0,computer="LM",path=["paused"],equals=1)])
            with self.assertRaisesRegex(ValueError,"conflicts"):VehicleProcedure(p,.02,False,False,radar_resolver=True)

    def test_short_response_does_not_oscillate(self):
        g=gimbal()
        for _ in range(20):
            g.step_rate(.02,[1,-1],[0,0,0],[1e-12,1e-12])
            self.assertTrue(0<=g.rate[0]<=1)
            self.assertTrue(-1<=g.rate[1]<=0)
        self.assertEqual(g.rate,[1.,-1.])

    def test_singularity_does_not_partially_advance(self):
        g=gimbal();g.limits[1]=[-100,100];g.angles[1]=89.99;g.rate[1]=10
        before=g.snapshot()
        with self.assertRaisesRegex(ValueError,'singularity'):
            g.step_rate(.02,[0,10],[0,0,0],[.02,.02])
        self.assertEqual(g.snapshot(),before)

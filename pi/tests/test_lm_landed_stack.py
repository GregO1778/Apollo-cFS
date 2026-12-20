import unittest
from lm_powered_acceptance import surface_configuration
from lm_landed_stack import landed


class LandedTest(unittest.TestCase):
    def test_staging(self):
        model = landed(surface_configuration([1737401.943,0,0],[0]*3,[1,0,0,0],[0]*3),123.)
        state = dict(channel5=0, channel6=0, channel11=0, channel12=0, channel30=0, channel32=0,
                     throttle=dict(positive=0,negative=0,zero=0))
        model.step(.02,0o777777,state)
        self.assertAlmostEqual(model.mass_geometry['mass_kg'],7047.5)
        self.assertTrue(model.landing_gear.attached)
        model.launch_enabled = True
        state['channel11'] = 0o10000
        model.step(.02,0o777777,state)
        self.assertFalse(model.separated)
        model.step(.02,0o777777,state)
        self.assertTrue(model.separated)
        self.assertFalse(model.landing_gear.attached)
        self.assertAlmostEqual(model.stage_events[0]['seconds'],123.055)
        for _ in range(15):
            model.step(.02,0o777777,state)
        self.assertEqual(model.ascent_engine.force,0)
        for _ in range(5):
            model.step(.02,0o777777,state)
        self.assertGreater(model.ascent_engine.force,0)
        self.assertEqual(len(model.stage_events),1)

    def test_shared_interval(self):
        from lm_flight_coupling import propagate_outputs, deliver_backup
        from unittest.mock import Mock
        model = Mock(imu_coarse_servo=None,imu_fine_torquer=None,descent_engine=None,
                     engine=False,propulsion_detached=True)
        model.ags_atca.mode='attitude_hold'
        model.step.side_effect=[dict(pipa=[0]*3,asa=[-1,0,1],asa_gyro=[160]*3),
                                dict(pipa=[0]*3,asa=[1,-2,0],asa_gyro=[480]*3)]
        ports=[0]*16+[0o777777]
        signals=propagate_outputs(model,dict(channel30=0o1000,input31=0o77777),
            [dict(cycle=5,address=5,value=1)],0,20,1000,ags_ports=ports)
        self.assertEqual(signals['asa_gyro'],[640]*3)
        self.assertEqual(signals['asa'],[0,-2,1])
        cpu=Mock()
        cpu.lib.cpu_port_packet.return_value=cpu.lib.cpu_input.return_value=0
        ags=dict(input_ports=[0]*5)
        deliver_backup(cpu,ags,model,signals,.02)
        cpu.advance.assert_called_once_with(.02)
        self.assertEqual([c.args for c in cpu.lib.cpu_port_packet.call_args_list],
                         [(0o15,0o777776),(0o16,1),(0o13,640),(0o11,640),(0o12,640)])
        signals['asa_gyro'][1]=4096
        with self.assertRaises(ValueError):
            deliver_backup(cpu,ags,model,signals,.02)
        cpu.advance.assert_called_once_with(.02)

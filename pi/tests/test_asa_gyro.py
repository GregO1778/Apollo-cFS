import math
import unittest
from lunar_environment import LunarEnvironment
from reference_frames import GyroscopeCalibration
from original_fleet import OriginalFleet

class AsaGyroTests(unittest.TestCase):
    def test_zero_rate_and_fractional_rotation(self):
        model=LunarEnvironment({'asa_gyro_calibration':{},'body_rate_rad_s':[.001,-.001,0]})
        sums=[0,0,0]
        for _ in range(50):
            signal=model.step(.02,0o777777)['asa_gyro']
            sums=[a+b for a,b in zip(sums,signal)]
        for actual,expected in zip(sums,[32000+.001*65536,32000-.001*65536,32000]):
            self.assertLess(abs(actual-expected),1)
        self.assertEqual(model.snapshot()['asa_gyro']['pulses_xyz'],sums)

    def test_prescribed_start_inside_interval(self):
        m=LunarEnvironment({'asa_gyro_calibration':{},'body_rate_rad_s':[.01,0,0],'body_rate_start_s':.01})
        signals=m.step(.02,0o777777)
        self.assertEqual(signals['asa_gyro'],[646,640,640])

    def test_explicit_mount_bias_and_scale(self):
        g=GyroscopeCalibration({'sensor_to_parent':[math.sqrt(.5),0,0,math.sqrt(.5)],'bias_rad_s':[.001,0,0],'scale_error':[0,.01,0]})
        v=g.measure([.1,0,0])
        self.assertAlmostEqual(v[0],.001)
        self.assertAlmostEqual(v[1],-.101)

    def test_invalid_sensor_config_and_frequency(self):
        for config in ({'bias_rad_s':[0,float('nan'),0]},{'unknown':0},{'scale_error':[1,0,0]}):
            with self.assertRaises(ValueError):GyroscopeCalibration(config)
        m=LunarEnvironment({'asa_gyro_calibration':{},'body_rate_rad_s':[.49,0,0]})
        with self.assertRaisesRegex(ValueError,'frequency'):m.step(.02,0o777777)

    def test_reported_drift_export_requires_available_data(self):
        from apollo17_calibration import profile
        c,e=profile('power_up_to_surface','system_activation',True)
        self.assertAlmostEqual(c['asa_gyro_calibration']['bias_rad_s'][0],-.32*math.pi/648000)
        self.assertTrue(e['gyro_drift_injected'])
        with self.assertRaises(ValueError):profile('power_up_to_surface','post_ascent',True)
        self.assertNotIn('asa_gyro_calibration',profile('power_up_to_surface','post_ascent')[0])

    def test_automatic_gyro_rejects_manual_wire_ownership(self):
        from procedure_schedule import VehicleProcedure
        for action,address in [('ags_packet',0o11),('ags_packet',0o12),('ags_packet',0o13),('input',9),('input',10),('input',11),('input_bit',9)]:
            p=dict(name='collision',duration=.02,events=[dict(at=0,computer='AGS',action=action,address=address,value=0)],checks=[dict(at=0,computer='LM',path=['paused'],equals=1)])
            with self.subTest(action=action,address=address):
                with self.assertRaisesRegex(ValueError,'conflicts'):VehicleProcedure(p,.02,False,False,asa_gyro=True)

    def test_original_ags_packet_axis_mapping(self):
        fleet=OriginalFleet()
        try:
            fleet.command({'command':'load'})
            fleet.command({'command':'connect_vehicle','configuration':{'asa_gyro_calibration':{},'body_rate_rad_s':[.001,.002,.003]}})
            before=fleet.snapshot()
            with self.assertRaisesRegex(ValueError,'owns'):
                fleet.schedule({'program':'FP8','at':0,'input':{'command':'ags_signal','signal':'p','value':1}})
            self.assertEqual(before,fleet.snapshot())
            s=fleet.command({'command':'step','seconds':.02})
            counts=s['vehicle']['asa_gyro']['pulses_xyz']
            self.assertEqual(counts,[641,642,643])
            self.assertEqual(s['computers']['FP8']['input_ports'][9:12],[counts[1]*64,counts[2]*64,counts[0]*64])
        finally:fleet.close()

if __name__=='__main__':unittest.main()

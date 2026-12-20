import copy
import math
import unittest
import json
from pathlib import Path
from lunar_environment import LunarEnvironment,RADIUS
from reference_frames import rotate,inverse,advance,AccelerometerCalibration
from radar_geometry import surface_range,rendezvous
from trajectory_comparison import compare
from historical_comparison import compare as compare_historical

class FramesRadarTrajectory(unittest.TestCase):
    def test_historical_comparison_detects_missing_events_and_wrong_altitude_reference(self):
        r=json.loads((Path(__file__).resolve().parents[1]/'references/apollo17-checkpoints.json').read_text())
        a=copy.deepcopy(r);a['tolerances']={'seconds':1,'altitude_m':1,'speed_m_s':1,'flight_path_deg':.1};a['tolerance_basis']='Test fixture only'
        self.assertTrue(compare_historical(r,a)['comparison_passed'])
        a['events']=[];self.assertFalse(compare_historical(r,a)['comparison_passed'])
        a['altitude_reference']='Mean lunar radius'
        with self.assertRaises(ValueError):compare_historical(r,a)
    def test_rotation_preserves_vectors_and_accumulates_angle(self):
        q=[1,0,0,0]
        for _ in range(1000):q=advance(q,[0,0,math.pi/2],.001)
        v=rotate(q,[1,0,0]);self.assertAlmostEqual(v[0],0,places=12);self.assertAlmostEqual(v[1],1,places=12)
        restored=rotate(inverse(q),v);self.assertAlmostEqual(restored[0],1,places=12)
    def test_tilt_separates_platform_and_body_measurements(self):
        q=[math.sqrt(.5),0,math.sqrt(.5),0]
        m=LunarEnvironment({'armed':True,'body_to_inertial':q});s=m.step(.02,0o777777&~0o2000)
        self.assertGreater(s['pipa'][0],0);self.assertEqual(s['pipa'][2],0)
        self.assertEqual(s['asa'][:2],[640,640]);self.assertGreater(s['asa'][2],640)
        self.assertGreater(m.velocity[0],0)
    def test_calibration_order_and_rejection(self):
        c=AccelerometerCalibration({'sensor_to_parent':[0,0,0,1],'bias_m_s2':[.1,0,0],'scale_error':[.01,0,0]})
        self.assertAlmostEqual(c.measure([2,0,0])[0],-1.92)
        for config in [{'body_to_inertial':[0,0,0,0]},{'body_rate_rad_s':[0,0,2]},{'asa_calibration':{'scale_error':[1,0,0]}}]:
            with self.assertRaises(ValueError):LunarEnvironment(config)
    def test_stage_release_preserves_velocity_and_fuel(self):
        m=LunarEnvironment({'attached_mass_kg':1500});before=m.snapshot();m.separate();after=m.snapshot()
        self.assertEqual(before['velocity_m_s'],after['velocity_m_s']);self.assertEqual(before['fuel_kg'],after['fuel_kg'])
        self.assertEqual(after['attached_mass_kg'],0);self.assertEqual(after['stage_events'][0]['released_mass_kg'],1500)
        with self.assertRaises(ValueError):m.separate()
    def test_radar_geometry_and_target_range_rate(self):
        self.assertAlmostEqual(surface_range([0,0,RADIUS+1000],[0,0,-1],RADIUS),1000,places=6)
        self.assertIsNone(surface_range([0,0,RADIUS+1000],[0,0,1],RADIUS))
        self.assertIsNone(surface_range([0,0,RADIUS+1000],[1,0,0],RADIUS))
        r=rendezvous([0,0,0],[0,0,0],[3,4,0],[.6,.8,0]);self.assertEqual(r['range_m'],5);self.assertAlmostEqual(r['range_rate_m_s'],1)
    def test_comparison_rejects_missing_samples_frames_and_bad_tolerances(self):
        r={'reference_body':'Moon','frame':'test-inertial','epoch':'test-zero','units':{'time':'s','position':'m','velocity':'m/s'},'source':'analytic test fixture, not historical','tolerance_basis':'unit test','tolerances':{'position_m':1,'velocity_m_s':.1},'samples':[{'seconds':0,'position_m':[0,0,0],'velocity_m_s':[0,0,0]}]}
        a=copy.deepcopy(r);self.assertTrue(compare(r,a)['comparison_passed'])
        a['samples'][0]['position_m'][0]=2;self.assertFalse(compare(r,a)['comparison_passed'])
        a['samples'][0]['seconds']=1;self.assertFalse(compare(r,a)['comparison_passed'])
        a['frame']='different'
        with self.assertRaises(ValueError):compare(r,a)
        a=copy.deepcopy(r);r['tolerances']['position_m']=float('nan')
        with self.assertRaises(ValueError):compare(r,a)

if __name__=='__main__':unittest.main()

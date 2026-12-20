import math
import unittest
from antenna_acquisition import AntennaAcquisition
from lunar_environment import LunarEnvironment,RADIUS

STAGE={'name':'descent-test','dry_mass_kg':1000,'fuel_kg':500,
       'separation_impulse_body_n_s':[300,0,0],'carries_landing_radar':True}
ACQUISITION={'boresight_body':[1,0,0],'capture_half_angle_deg':5,
             'acquisition_seconds':.04,'maximum_range_m':2000,
             'calibration_source':'Analytic test fixture, not flight calibration'}

class StageAcquisitionTests(unittest.TestCase):
    def test_separation_conserves_momentum_and_disconnects_landing_radar(self):
        model=LunarEnvironment({'attached_stage':STAGE,'radar':{'target_position_m':[1000,0,RADIUS+10000]}})
        model.velocity=[3,4,5];mass=model.dry+model.fuel
        model.separate();event=model.stage_events[0]
        for i in range(3):
            self.assertAlmostEqual(mass*model.velocity[i]+1500*event['released_velocity_m_s'][i],(mass+1500)*[3,4,5][i])
        self.assertEqual(event['released_fuel_kg'],500)
        self.assertEqual(model.fuel,2000)
        samples={s['selection']:s for s in model.radar_samples()}
        self.assertTrue(samples[1]['good'])
        self.assertTrue(all(not samples[i]['good'] for i in (4,5,6,7)))
        signals=model.step(.02,0o777777)
        self.assertEqual(signals['pipa'][0],6)
        self.assertGreater(signals['asa'][0],640)
        self.assertEqual(model.step(.02,0o777777)['pipa'][0],0)
        with self.assertRaises(ValueError):model.separate()

    def test_acquisition_requires_continuous_visibility_and_restarts_after_loss(self):
        a=AntennaAcquisition(ACQUISITION)
        self.assertFalse(a.update(0,[1,0,0],1000,True))
        self.assertTrue(a.update(.04,[1,0,0],1000,True))
        self.assertFalse(a.update(.05,[0,1,0],1000,True))
        self.assertFalse(a.update(.06,[1,0,0],1000,True))
        self.assertFalse(a.update(.08,[1,0,0],1000,False))
        self.assertFalse(a.update(.10,[1,0,0],1000,True))
        self.assertTrue(a.update(.14,[1,0,0],1000,True))
        self.assertFalse(a.update(.15,[1,0,0],3000,True))
        with self.assertRaises(ValueError):a.update(.14,[1,0,0],1000,True)

    def test_acquisition_controls_both_encoded_rendezvous_samples(self):
        m=LunarEnvironment({'radar':{'target_position_m':[1000,0,RADIUS+10000],
            'rendezvous_acquisition':ACQUISITION}})
        self.assertTrue(all(not s['good'] for s in m.radar_samples() if s['selection'] in (1,2)))
        m.step(.02,0o777777);m.step(.02,0o777777)
        self.assertTrue(all(s['good'] for s in m.radar_samples() if s['selection'] in (1,2)))
        m.attitude=[math.sqrt(.5),0,0,math.sqrt(.5)]
        self.assertTrue(all(not s['good'] for s in m.radar_samples() if s['selection'] in (1,2)))

    def test_invalid_configurations_are_rejected(self):
        with self.assertRaises(ValueError):LunarEnvironment({'attached_stage':STAGE,'attached_mass_kg':10})
        with self.assertRaises(ValueError):AntennaAcquisition({**ACQUISITION,'calibration_source':''})
        with self.assertRaises(ValueError):LunarEnvironment({'radar':{'rendezvous_acquisition':ACQUISITION}})

if __name__=='__main__':unittest.main()

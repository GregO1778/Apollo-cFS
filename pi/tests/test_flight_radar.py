import unittest
from flight_radar import FlightRadar, sample, FT
from lunar_environment import RADIUS, LunarEnvironment
from original_cfs_client import encode_radar

class FlightRadarTests(unittest.TestCase):
    def test_range_rate_sign_and_bias(self):
        radar=FlightRadar({'target_position_m':[1000,0,RADIUS+10000], 'target_velocity_m_s':[.6278*FT,0,0]})
        values={s['selection']:s for s in radar.readings([0,0,RADIUS+10000],[0,0,0],[1,0,0,0],RADIUS,0)}
        self.assertEqual(values[2]['word'],16999)
        self.assertEqual(values[1]['word'],round(1000/(9.38*FT)))
        self.assertTrue(values[1]['good'])
        self.assertEqual([values[s]['word'] for s in (4,5,6)],[12288]*3)

    def test_no_target_and_no_surface_echo(self):
        radar=FlightRadar({})
        values={s['selection']:s for s in radar.readings([0,0,RADIUS+10000],[0,0,0],[0,1,0,0],RADIUS,0)}
        self.assertFalse(any(s['good'] for s in values.values()))

    def test_occulted_target_is_bad(self):
        radar=FlightRadar({'target_position_m':[0,0,-RADIUS-10000]})
        values={s['selection']:s for s in radar.readings([0,0,RADIUS+10000],[0,0,0],[1,0,0,0],RADIUS,0)}
        self.assertFalse(values[1]['good']);self.assertFalse(values[2]['good'])

    def test_landing_range_switch_and_overflow(self):
        model=LunarEnvironment({})
        values={s['selection']:s for s in model.radar_samples()}
        self.assertTrue(values[7]['high_scale']);self.assertTrue(values[7]['good'])
        self.assertFalse(sample(7,32768)['good'])
        self.assertFalse(sample(7,-1)['good'])
        self.assertFalse(sample(7,float('nan'))['good'])

    def test_wire_flags(self):
        packet=encode_radar(7,123,True,True)
        self.assertEqual(packet[5],5)
        self.assertEqual(int.from_bytes(packet[8:12],'big'),31)
        self.assertEqual(int.from_bytes(packet[12:16],'big'),123)
        with self.assertRaises(ValueError):encode_radar(3,0)

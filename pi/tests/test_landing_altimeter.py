import copy
import math
import unittest
from landing_altimeter import LandingAltimeter, C, CARRIER_HZ, TRANSITION_M
from flight_radar import FlightRadar, FT
from landing_radar_beams import LandingRadarBeams
from terrain_surface import TerrainSurface
from lunar_environment import RADIUS
from test_landing_radar_beams import fixture
from test_terrain_surface import patch

def config(acquisition=0):
    return dict(tracker=dict(time_constant_s=.02, maximum_slew_hz_s=1e12,
                            capture_error_hz=1e12, acquisition_seconds=acquisition,
                            loss_seconds=.02, minimum_return_weight=.001),
                initial_low_scale=False, provenance="Synthetic dynamics; handbook nominal converter")

def channels(speed=0):
    # Independent phase-rate equivalent of a two-way 9.58 GHz return.
    total=2*9.58e9*speed/299792458.
    return [dict(data_good=True,frequency_hz=total*16/15),
            dict(data_good=True,frequency_hz=total*16/15),
            dict(data_good=True,frequency_hz=0.)]

class AltimeterTests(unittest.TestCase):
    def test_signed_doppler_cancellation(self):
        for distance in (0,10,1000,10000):
            for speed in (-150,0,150):
                s=LandingAltimeter(config()).update(0,distance,speed,1,channels(speed))
                self.assertTrue(s["data_good"])
                self.assertAlmostEqual(s["range_m"],distance,places=9)
                self.assertTrue(s["high_scale"])

    def test_compensation_error_reaches_range_measurement(self):
        d=channels(100);d[0]["frequency_hz"]+=100
        state=LandingAltimeter(config()).update(0,1000,100,1,d)
        # A 46.875 Hz cancellation error divided by nominal Hz/m.
        expected=1000-46.875*299792458*.007/(2*8e6)
        self.assertAlmostEqual(state["range_m"],expected,places=10)

    def test_range_requires_tl1_and_tl2_but_not_tl3(self):
        for failed,expected in ((0,False),(1,False),(2,True)):
            d=channels();d[failed]["data_good"]=False
            s=LandingAltimeter(config()).update(0,1000,0,1,d)
            self.assertEqual(s["data_good"],expected)

    def test_measured_scale_switch_and_sample_scale_consistency(self):
        m=LandingAltimeter(config())
        first=m.update(0,TRANSITION_M,0,1,channels())
        self.assertTrue(first["high_scale"]);self.assertFalse(first["next_high_scale"])
        second=m.update(.02,TRANSITION_M,0,1,channels())
        self.assertFalse(second["high_scale"])
        self.assertAlmostEqual(second["slope_hz_s"]/first["slope_hz_s"],5)
        self.assertAlmostEqual(second["range_m"],TRANSITION_M)

    def test_switch_reacquires_in_new_frequency_domain(self):
        m=LandingAltimeter(config(.02))
        self.assertFalse(m.update(0,10,0,1,channels())["data_good"])
        self.assertTrue(m.update(.02,10,0,1,channels())["data_good"])
        self.assertFalse(m.update(.04,10,0,1,channels())["data_good"])
        self.assertTrue(m.update(.06,10,0,1,channels())["data_good"])

    def test_missing_or_weak_echo_cannot_deliver_held_good_range(self):
        m=LandingAltimeter(config());m.update(0,1000,0,1,channels())
        self.assertFalse(m.update(.02,None,None,0,channels())["data_good"])
        self.assertFalse(m.update(.04,1000,0,0,channels())["data_good"])

    def test_negative_compensated_range_rejected(self):
        d=channels();d[0]["frequency_hz"]=1e6
        s=LandingAltimeter(config()).update(0,1,0,1,d)
        self.assertFalse(s["data_good"]);self.assertIsNone(s["range_m"])

    def test_invalid_input_is_atomic_including_after_scale_change(self):
        m=LandingAltimeter(config());m.update(1,10,0,1,channels())
        before=m.snapshot()
        cases=[(0,10,0,1,channels()),(float("nan"),10,0,1,channels()),
               (62,10,0,1,channels()),(1.02,-1,0,1,channels()),
               (1.02,None,0,1,channels()),(1.02,10,0,-1,channels())]
        bad=channels();bad[0]["frequency_hz"]=None
        cases.append((1.02,10,0,1,bad))
        for values in cases:
            with self.assertRaises(ValueError):m.update(*values)
            self.assertEqual(m.snapshot(),before)

    def test_flight_radar_encodes_fm_scale(self):
        c=fixture();c["altimeter_fm"]=config()
        terrain=TerrainSurface(patch(),[0,0,0])
        r=FlightRadar(dict(landing_beams=c),terrain=terrain)
        first={s["selection"]:s for s in r.readings([0,0,RADIUS+10],[0,0,0],[1,0,0,0],RADIUS,0)}
        second={s["selection"]:s for s in r.readings([0,0,RADIUS+10],[0,0,0],[1,0,0,0],RADIUS,.02)}
        self.assertTrue(first[7]["high_scale"]);self.assertFalse(second[7]["high_scale"])
        self.assertEqual(first[7]["word"],round(10/(1.079*FT*5)))
        self.assertEqual(second[7]["word"],round(10/(1.079*FT)))

    def test_third_velocity_beam_loss_preserves_range_only(self):
        c=fixture();c["altimeter_fm"]=config()
        c["velocity_beams"][2]["rays"]=[dict(direction_navigation=[1,0,-.001],weight=1)]
        r=FlightRadar(dict(landing_beams=c),terrain=TerrainSurface(patch(),[0,0,0]))
        values={s["selection"]:s for s in r.readings([0,0,RADIUS+10],[0,0,0],[1,0,0,0],RADIUS,0)}
        self.assertTrue(values[7]["good"])
        self.assertFalse(any(values[i]["good"] for i in (4,5,6)))

    def test_first_velocity_beam_loss_removes_range(self):
        c=fixture();c["altimeter_fm"]=config()
        c["velocity_beams"][0]["rays"]=[dict(direction_navigation=[1,0,-.001],weight=1)]
        r=FlightRadar(dict(landing_beams=c),terrain=TerrainSurface(patch(),[0,0,0]))
        values={s["selection"]:s for s in r.readings([0,0,RADIUS+10],[0,0,0],[1,0,0,0],RADIUS,0)}
        self.assertFalse(values[7]["good"])

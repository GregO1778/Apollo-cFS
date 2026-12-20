import copy
import math
import unittest
from landing_radar_beams import LandingRadarBeams, C
from radar_frequency_tracker import FrequencyTracker
from terrain_surface import TerrainSurface
from flight_radar import FlightRadar, BEAMS, FT
from reference_frames import rotate, advance
from lunar_environment import RADIUS
from test_terrain_surface import patch

def fixture():
    directions=[[.3,0,-1],[-.3,0,-1],[0,.3,-1]]
    return dict(position=1,doppler_frequency_hz=10.51e9,reference_range_m=10,
        velocity_beams=[dict(direction_navigation=d,rays=[dict(direction_navigation=d,weight=1)]) for d in directions],
        altimeter_rays=[dict(direction_navigation=[0,0,-1],weight=1)],
        minimum_altimeter_return_weight=.001,
        tracker=dict(time_constant_s=.1,maximum_slew_hz_s=1e9,capture_error_hz=1e6,
                     acquisition_seconds=0,loss_seconds=.05,minimum_return_weight=.001),
        provenance="Synthetic beam geometry and tracker parameters; no flight calibration")

class LandingBeamTests(unittest.TestCase):
    def test_three_beams_reconstruct_flat_ground_velocity(self):
        terrain=TerrainSurface(patch(),[0,0,0]);model=LandingRadarBeams(fixture(),terrain)
        state=model.evaluate([0,0,RADIUS+10],[3,-2,-1],[1,0,0,0],terrain,0)
        self.assertTrue(state["velocity_good"])
        for actual,expected in zip(state["velocity_navigation_m_s"],[3,-2,-1]):
            self.assertAlmostEqual(actual,expected,places=12)
        self.assertAlmostEqual(state["range_m"],10)
    def test_reconstruction_respects_rotated_navigation_frame(self):
        terrain=TerrainSurface(patch(),[0,0,0]);model=LandingRadarBeams(fixture(),terrain)
        q=advance([1,0,0,0],[0,0,1],.7)
        state=model.evaluate([0,0,RADIUS+10],rotate(q,[3,-2,-1]),q,terrain,0)
        for actual,expected in zip(state["velocity_navigation_m_s"],[3,-2,-1]):
            self.assertAlmostEqual(actual,expected,places=11)
    def test_individual_rotating_surface_velocities(self):
        omega=[.00001,0,0];terrain=TerrainSurface(patch(),omega)
        model=LandingRadarBeams(fixture(),terrain)
        state=model.evaluate([0,0,RADIUS+10],[0,0,0],[1,0,0,0],terrain,0)
        self.assertAlmostEqual(state["velocity_navigation_m_s"][1],omega[0]*(RADIUS+10),places=9)
    def test_inverse_fourth_power_centroid_matches_independent_sum(self):
        c=fixture()
        c["velocity_beams"][0]["rays"]=[
            dict(direction_navigation=[0,0,-1],weight=1),
            dict(direction_navigation=[1,0,-1],weight=2)]
        terrain=TerrainSurface(patch(),[0,0,0]);model=LandingRadarBeams(c,terrain)
        state=model.evaluate([0,0,RADIUS+10],[4,0,0],[1,0,0,0],terrain,0)
        # First ray power 1; second power 2/(sqrt(2)^4)=1/2.
        expected=(.5*(4/math.sqrt(2)))/1.5
        self.assertAlmostEqual(state["beams"][0]["radial_speed_m_s"],expected,places=10)
        self.assertAlmostEqual(state["beams"][0]["return_weight"],1.5,places=10)
        self.assertGreater(state["beams"][0]["speed_spread_m_s"],0)
    def test_altitude_failure_does_not_remove_velocity_lock(self):
        c=fixture();c["altimeter_rays"]=[dict(direction_navigation=[1,0,-.01],weight=1)]
        terrain=TerrainSurface(patch(),[0,0,0])
        radar=FlightRadar(dict(landing_beams=c),terrain=terrain)
        values={r["selection"]:r for r in radar.readings([0,0,RADIUS+10],[1,0,0],[1,0,0,0],RADIUS,0)}
        self.assertFalse(values[7]["good"])
        self.assertTrue(all(values[i]["good"] for i in (4,5,6)))
    def test_missing_doppler_footprint_invalidates_velocity_group(self):
        c=fixture();c["velocity_beams"][0]["rays"]=[dict(direction_navigation=[1,0,-.01],weight=1)]
        terrain=TerrainSurface(patch(),[0,0,0])
        radar=FlightRadar(dict(landing_beams=c),terrain=terrain)
        values={r["selection"]:r for r in radar.readings([0,0,RADIUS+10],[0,0,0],[1,0,0,0],RADIUS,0)}
        self.assertTrue(values[7]["good"])
        self.assertFalse(any(values[i]["good"] for i in (4,5,6)))
    def test_dark_surface_and_detachment_inhibit_measurements(self):
        terrain=TerrainSurface(patch(reflectivity=0),[0,0,0])
        radar=FlightRadar(dict(landing_beams=fixture()),terrain=terrain)
        self.assertFalse(any(r["good"] for r in radar.readings([0,0,RADIUS+10],[0,0,0],[1,0,0,0],RADIUS,0)))
        terrain=TerrainSurface(patch(),[0,0,0]);radar=FlightRadar(dict(landing_beams=fixture()),terrain=terrain)
        radar.landing_available=False
        self.assertFalse(any(r["good"] for r in radar.readings([0,0,RADIUS+10],[0,0,0],[1,0,0,0],RADIUS,0)))
    def test_counts_match_luminary_component_scales(self):
        terrain=TerrainSurface(patch(),[0,0,0]);radar=FlightRadar(dict(landing_beams=fixture()),terrain=terrain)
        v=[3,-2,-1]
        values={r["selection"]:r for r in radar.readings([0,0,RADIUS+10],v,[1,0,0,0],RADIUS,0)}
        for selection,scale in ((4,-.644*FT),(5,1.212*FT),(6,.8668*FT)):
            expected=math.floor(12288+sum(x*y for x,y in zip(v,BEAMS[1][selection]))/scale+.5)
            self.assertEqual(values[selection]["word"],expected)
        self.assertEqual(values[7]["word"],math.floor(10/(1.079*FT)+.5))
        self.assertFalse(radar.snapshot()["landing_beams"]["flight_calibration_verified"])
    def test_invalid_geometry_and_antenna_position_rejected(self):
        terrain=TerrainSurface(patch(),[0,0,0])
        c=fixture();c["velocity_beams"][2]=copy.deepcopy(c["velocity_beams"][1])
        with self.assertRaisesRegex(ValueError,"singular"):LandingRadarBeams(c,terrain)
        with self.assertRaisesRegex(ValueError,"terrain"):LandingRadarBeams(fixture(),None)
        with self.assertRaisesRegex(ValueError,"position"):FlightRadar(dict(position=2,landing_beams=fixture()),terrain=terrain)
        for w in (0,-1,float("nan"),True):
            c=fixture();c["altimeter_rays"][0]["weight"]=w
            with self.assertRaises(ValueError):LandingRadarBeams(c,terrain)

class FrequencyTrackerTests(unittest.TestCase):
    def test_first_order_step_response_and_slew_limit(self):
        c=fixture()["tracker"];tracker=FrequencyTracker(c)
        tracker.update(0,0,1)
        self.assertAlmostEqual(tracker.update(.1,100,1)["frequency_hz"],100*(1-math.exp(-1)))
        c["maximum_slew_hz_s"]=10;tracker=FrequencyTracker(c);tracker.update(0,0,1)
        self.assertAlmostEqual(tracker.update(.1,100,1)["frequency_hz"],1)
    def test_acquisition_dropout_and_reacquisition(self):
        c=fixture()["tracker"];c["acquisition_seconds"]=.1
        tracker=FrequencyTracker(c)
        for t,f,p,good in [(0,10,1,False),(.1,10,1,True),(.11,None,0,False),
                            (.12,10,1,True),(.13,None,0,False),(.2,None,0,False),
                            (.21,10,1,False),(.31,10,1,True)]:
            self.assertEqual(tracker.update(t,f,p)["data_good"],good)
    def test_capture_error_invalidates_even_retained_lock(self):
        c=fixture()["tracker"];c.update(capture_error_hz=1,maximum_slew_hz_s=1)
        tracker=FrequencyTracker(c);tracker.update(0,0,1)
        state=tracker.update(.01,100,1)
        self.assertTrue(state["locked"]);self.assertFalse(state["data_good"])
    def test_repeated_observation_and_invalid_time(self):
        tracker=FrequencyTracker(fixture()["tracker"]);tracker.update(1,10,1)
        expected=tracker.snapshot()
        self.assertEqual(tracker.update(1,10,1),expected)
        for t in (0,True,float("nan"),62):
            with self.assertRaises(ValueError):tracker.update(t,10,1)
        self.assertEqual(tracker.snapshot(),expected)

if __name__=="__main__":unittest.main()

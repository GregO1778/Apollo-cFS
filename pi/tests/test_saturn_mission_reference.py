import math,unittest
from unittest.mock import patch
from pathlib import Path
from saturn_reference_frames import SaturnReferenceFrames
from saturn_mission_reference import mission,frames,clock,initial_state,observe
from reference_frames import rotate,multiply
from rigid_body import cross
from saturn_flight import SaturnFlight
from saturn_flight_fixture import configuration


class MissionReferenceTests(unittest.TestCase):
    def test_published_epoch_and_fixed_point_encoding(self):
        c=clock();self.assertEqual(c['preflight_gmt_seconds'],19963.04)
        self.assertEqual(c['encoded_preflight_gmt_seconds'],19963.0390625)
        self.assertAlmostEqual(c['encoding_error_seconds'],-.0009375,places=10)
        self.assertFalse(c['physical_grr_timing_verified'])

    def test_pad_state_matches_report_coordinates(self):
        r=initial_state([1,0,0,0],[0,0,0]);s=frames().geodetic_state(-16.96,r['position_m'],r['velocity_m_s'])
        self.assertAlmostEqual(s['latitude_deg'],28.608422,places=10)
        self.assertAlmostEqual(s['longitude_deg'],-80.604133,places=10)
        self.assertAlmostEqual(s['altitude_m'],111.65,places=7)
        self.assertGreater(s['speed_m_s'],400);self.assertLess(s['speed_m_s'],420)
        self.assertFalse(r['flight_calibration_verified'])

    def test_pad_x_agrees_with_independently_archived_initial_radius(self):
        # GFP P.OXSA=6373382.0, rounded to metres; this is a cross-source check,
        # not an orbit tolerance or a fitted launch parameter.
        r=initial_state([1,0,0,0],[0,0,0]);self.assertAlmostEqual(r['iu']['position_m'][0],6373382.,delta=.5)

    def test_rotated_offset_recovers_same_material_iu_state(self):
        q=[math.cos(.2),0,math.sin(.2),0];arm=[40.,2.,-3.];r=initial_state(q,arm)
        p=[a+b for a,b in zip(r['position_m'],rotate(q,arm))]
        v=[a+b for a,b in zip(r['velocity_m_s'],rotate(q,cross(r['body_rate_rad_s'],arm)))]
        for a,b in zip(p,r['iu']['position_m']):self.assertAlmostEqual(a,b,places=8)
        for a,b in zip(v,r['iu']['velocity_m_s']):self.assertAlmostEqual(a,b,places=10)
        self.assertGreater(math.dist(r['velocity_m_s'],v),.001)

    def test_frame_epoch_affects_longitude_but_not_space_fixed_speed(self):
        f=frames();p=initial_state([1,0,0,0],[0,0,0])
        a=f.geodetic_state(-16.96,p['position_m'],p['velocity_m_s']);b=f.geodetic_state(83.04,p['position_m'],p['velocity_m_s'])
        self.assertAlmostEqual(b['longitude_deg']-a['longitude_deg'],-.417807418,places=9)
        self.assertEqual(a['speed_m_s'],b['speed_m_s']);self.assertAlmostEqual(a['altitude_m'],b['altitude_m'],places=7)

    def test_geodetic_inverse_against_independent_forward_at_all_latitudes(self):
        f=frames();a=6378166.;e2=(1/298.3)*(2-1/298.3)
        for lat in (-90.,-70.,0.,28.6,89.99,90.):
            for height in (0.,111.65,170500.,313700.,400000000.):
                phi=math.radians(lat);lam=math.radians(33.);n=a/math.sqrt(1-e2*math.sin(phi)**2)
                earth=[(n+height)*math.cos(phi)*math.cos(lam),(n+height)*math.cos(phi)*math.sin(lam),(n*(1-e2)+height)*math.sin(phi)]
                p=[sum(x*y for x,y in zip(row,earth)) for row in f.basis]
                s=f.geodetic_state(-16.96,p,[3.,4.,0.]);self.assertAlmostEqual(s['altitude_m'],height,delta=1e-6)
                self.assertAlmostEqual(s['latitude_deg'],lat,places=9);self.assertEqual(s['speed_m_s'],5.)

    def test_report_observation_uses_mount_instead_of_com(self):
        c=configuration();p=SaturnFlight(c);offset=[2.,1.,0.]
        arm=[a+b-d for a,b,d in zip(p.geometry['payload']['center'],offset,p.properties['center'])]
        start=initial_state([1,0,0,0],arm)
        for name in ('position_m','velocity_m_s','body_to_inertial','body_rate_rad_s'):c[name]=start[name]
        p=SaturnFlight(c);s=observe(p,'payload',offset,-16.96)
        self.assertAlmostEqual(s['altitude_m'],111.65,places=7)
        com=frames().geodetic_state(-16.96,p.position,p.velocity)
        self.assertGreater(abs(com['altitude_m']-s['altitude_m']),5)
        self.assertEqual(s['reference_point'],'configured IU mount')
        p.fault='test';
        with self.assertRaises(ValueError):observe(p,'payload',offset,-16.96)

    def test_catalog_edits_fail_closed(self):
        with patch.object(Path,'read_bytes',return_value=b'{}'):
            with self.assertRaisesRegex(ValueError,'catalog'):mission()

    def test_invalid_iu_geometry_and_geodetic_states_rejected(self):
        for q,arm in (([0,0,0,0],[0,0,0]),([1,0,0,0],[float('nan'),0,0])):
            with self.assertRaises(ValueError):initial_state(q,arm)
        f=frames()
        with self.assertRaises(ValueError):f.geodetic_state(0,[0,0,0],[0,0,0])
        with self.assertRaises(ValueError):f.geodetic_state(float('nan'),[7e6,0,0],[0,0,0])


if __name__=='__main__':unittest.main()

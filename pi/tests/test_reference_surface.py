import math,unittest
from reference_surface import ReferenceSurface
from saturn_mission_reference import surface_definition,initial_state,initialize_vehicle,frames,mission
from saturn_flight import SaturnFlight
from saturn_flight_fixture import configuration
from saturn_navigation_acceptance import navigation_configuration
from staging import ReleasedStage


class ReferenceSurfaceTests(unittest.TestCase):
    def test_published_iu_is_above_ellipsoid_but_below_equatorial_sphere(self):
        d=mission();surface=ReferenceSurface(d['semi_major_m'],surface_definition())
        p=initial_state([1,0,0,0],[0,0,0])['position_m']
        self.assertLess(math.hypot(*p),d['semi_major_m'])
        self.assertGreater(surface.level(p),0);self.assertAlmostEqual(surface.height(p),111.65,places=7)

    def test_geodetic_height_against_independent_forward_formula(self):
        a=1000.;f=.1;s=ReferenceSurface(a,dict(semi_major_m=a,flattening=f,axis_inertial=[0,0,1],provenance='Analytic test'))
        for angle in (-90,-60,0,30,89.99,90):
            lat=math.radians(angle);e=f*(2-f);n=a/math.sqrt(1-e*math.sin(lat)**2)
            for h in (0,1,10000):
                p=[(n+h)*math.cos(lat),0,(n*(1-e)+h)*math.sin(lat)]
                self.assertAlmostEqual(s.height(p),h,places=8)

    def test_polar_released_stage_can_start_below_equatorial_radius(self):
        s=ReferenceSurface(10,dict(semi_major_m=10.,flattening=.1,axis_inertial=[1,0,0],provenance='Test'))
        b=ReleasedStage('polar',1,[9.01,0,0],[-1,0,0],0,1e-20,10,surface=s)
        b.step(.02);self.assertIsNotNone(b.impact);self.assertAlmostEqual(b.seconds,.01,places=11)
        self.assertAlmostEqual(b.position[0],9,places=12);self.assertAlmostEqual(b.snapshot()['altitude_m'],0,places=12)

    def test_ellipsoid_flythrough_detected_with_both_endpoints_outside(self):
        s=ReferenceSurface(1,dict(semi_major_m=1.,flattening=.1,axis_inertial=[1,0,0],provenance='Test'))
        b=ReleasedStage('cross',1,[-2,0,0],[200,0,0],0,1e-20,1,surface=s)
        b.step(.02);self.assertAlmostEqual(b.seconds,.0055,places=11);self.assertAlmostEqual(b.position[0],-.9,places=12)

    def test_source_initialization_connects_real_iu_state_to_rotating_pad(self):
        seq=dict(ignition_seconds=10.41,release_seconds=17.2,liftoff_distance_m=.001,provenance='Synthetic hardware test')
        r=initialize_vehicle(configuration(),navigation_configuration(),[1,0,0,0],seq)
        p=SaturnFlight(r['vehicle_config']);p.advance(.02)
        iu=p.point_state('payload',[0,0,0]);view=frames().geodetic_state(-16.96+.02,iu['position_m'],iu['velocity_m_s'])
        self.assertAlmostEqual(view['altitude_m'],111.65,places=7)
        self.assertAlmostEqual(view['latitude_deg'],28.608422,places=8)
        self.assertAlmostEqual(view['longitude_deg'],-80.604133,places=8)
        self.assertGreater(math.hypot(*p.pad.force)/p.properties['mass'],9)
        self.assertFalse(r['flight_calibration_verified'])

    def test_atmosphere_uses_same_geodetic_height(self):
        from saturn_atmosphere import SaturnAtmosphere
        from test_saturn_atmosphere import config
        d=mission();c=config();c['radius_m']=d['semi_major_m']
        for row in c['profile']:row['pressure_pa']=100000*(1-row['altitude_m']/2e6)
        a=SaturnAtmosphere(c,ReferenceSurface(d['semi_major_m'],surface_definition()))
        p=initial_state([1,0,0,0],[0,0,0])['position_m']
        self.assertAlmostEqual(a.pressure(p),100000*(1-111.65/2e6),places=7)

    def test_invalid_surface_definition_rejected(self):
        for axis,f in (([0,0,2],.1),([0,0,1],-.1)):
            with self.assertRaises(ValueError):ReferenceSurface(1,dict(semi_major_m=1,flattening=f,axis_inertial=axis,provenance='Test'))

if __name__=='__main__':unittest.main()

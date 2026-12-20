import math,unittest
from saturn_reference_frames import SaturnReferenceFrames


def fixture(**changes):
    c=dict(latitude_deg=0.,longitude_deg=0.,flight_azimuth_deg=90.,semi_major_m=1000.,
           flattening=0.,earth_rate_rad_s=.001,grr_range_seconds=-10.,provenance='Synthetic analytic frame test')
    c.update(changes);return SaturnReferenceFrames(**c)


class FramesTests(unittest.TestCase):
    def close(self,a,b,tol=1e-9):
        for x,y in zip(a,b):self.assertAlmostEqual(x,y,delta=tol)

    def test_stationary_equatorial_instrument_has_inertial_velocity_and_acceleration(self):
        r=fixture().to_navigation(-10.,[10.,0,0],[0,0,0],[0,0,0])
        self.close(r['position_m'],[1010.,0,0]);self.close(r['velocity_m_s'],[0,0,1.01]);self.close(r['acceleration_m_s2'],[-.00101,0,0])

    def test_quarter_turn_of_stationary_pad(self):
        r=fixture().to_navigation(-10+math.pi/(2*.001),[0,0,0],[0,0,0],[0,0,0])
        self.close(r['position_m'],[0,0,1000]);self.close(r['velocity_m_s'],[-1,0,0])

    def test_round_trip_with_all_transport_terms(self):
        f=fixture(latitude_deg=28.608422,longitude_deg=-80.604133,flight_azimuth_deg=91.503,flattening=.003)
        p,v,a=[100.,-20.,300.],[4.,-7.,9.],[.2,.3,-.4]
        for t in (-16.96,0.,713.,11918.):
            n=f.to_navigation(t,p,v,a);r=f.to_launch_site(t,n['position_m'],n['velocity_m_s'],n['acceleration_m_s2'])
            self.close(r['position_m'],p);self.close(r['velocity_m_s'],v);self.close(r['acceleration_m_s2'],a)

    def test_velocity_and_acceleration_match_independent_position_differentiation(self):
        f=fixture(latitude_deg=30.,longitude_deg=40.,flight_azimuth_deg=110.);t=200.;h=.02
        p,v,a=[300.,-50.,200.],[2.,-3.,4.],[.1,.2,.3]
        def position(dt):
            return f.to_navigation(t+dt,[x+dt*y+.5*dt*dt*z for x,y,z in zip(p,v,a)],v,a)['position_m']
        before,here,after=position(-h),position(0.),position(h)
        state=f.to_navigation(t,p,v,a)
        self.close([(y-x)/(2*h) for x,y in zip(before,after)],state['velocity_m_s'],1e-7)
        self.close([(x-2*y+z)/h**2 for x,y,z in zip(before,here,after)],state['acceleration_m_s2'],1e-8)

    def test_oblate_pole_uses_polar_radius(self):
        r=fixture(latitude_deg=90.,flattening=.1).to_navigation(-10,[0,0,0],[0,0,0],[0,0,0])
        self.close(r['position_m'],[900,0,0]);self.close(r['velocity_m_s'],[0,0,0])

    def test_invalid_configuration_and_state(self):
        for c in ({'latitude_deg':91},{'flattening':1},{'earth_rate_rad_s':0},{'provenance':''},{'semi_major_m':float('nan')}):
            with self.assertRaises(ValueError):fixture(**c)
        with self.assertRaises(ValueError):fixture().to_navigation(float('nan'),[0]*3,[0]*3,[0]*3)


if __name__=='__main__':unittest.main()

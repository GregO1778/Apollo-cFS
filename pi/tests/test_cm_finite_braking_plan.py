import math,unittest
from cm_finite_braking_plan import plan
from cm_rendezvous_navigation import predict

class FiniteBrakingPlanTests(unittest.TestCase):
    def test_accounts_for_gravity_during_burn_and_handoff(self):
        mu=3.986032e14;r=6678166.;radius=6378166.;j2=.0010826
        position=[r,0.,0.];velocity=[0.,math.sqrt(mu/r),0.]
        target_position=[r,30000.,0.];target_velocity=[0.,math.sqrt(mu/r)+100.,0.]
        target=lambda t:predict(target_position,target_velocity,t,mu,radius,j2,step=.25)
        result=plan(position,velocity,0.,target,12000.,91188.544,3151.0396,mu,radius,j2)
        self.assertGreater(result['duration_s'],0.)
        self.assertLess(math.dist(result['predicted_endpoint']['velocity_m_s'],result['target_endpoint']['velocity_m_s']),.0001)
        self.assertGreater(math.dist(result['delta_inertial_m_s'],[0.,100.,0.]),.1)
        self.assertEqual(position,[r,0.,0.])
    def test_midpoint_estimate_against_distributed_rocket_impulses(self):
        mu=3.986032e14;r=6678166.;radius=6378166.;j2=.0010826
        position=[r,0.,0.];velocity=[0.,math.sqrt(mu/r),0.]
        target=lambda t:predict([r,30000.,0.],[0.,math.sqrt(mu/r)+100.,0.],t,mu,radius,j2)
        mass=12000.;thrust=91188.544;exhaust=3151.0396
        result=plan(position,velocity,0.,target,mass,thrust,exhaust,mu,radius,j2)
        delta=result['delta_inertial_m_s'];unit=[x/math.hypot(*delta) for x in delta]
        dt=result['duration_s']/200;state=dict(position_m=position,velocity_m_s=velocity)
        for _ in range(200):
            state=predict(state['position_m'],state['velocity_m_s'],dt/2,mu,radius,j2)
            after=mass-thrust/exhaust*dt;impulse=exhaust*math.log(mass/after)
            state=predict(state['position_m'],[x+impulse*y for x,y in zip(state['velocity_m_s'],unit)],dt/2,mu,radius,j2)
            mass=after
        state=predict(state['position_m'],state['velocity_m_s'],result['handoff_s'],mu,radius,j2)
        self.assertLess(math.dist(state['velocity_m_s'],result['target_endpoint']['velocity_m_s']),.1)
    def test_bad_propulsion_fails_before_navigation(self):
        for mass in (0.,-1.,float('nan'),True):
            with self.assertRaises(ValueError):plan([1,0,0],[0,1,0],0.,lambda t:None,mass,1.,1.,1.,1.,0.)
    def test_excessive_burn_is_rejected(self):
        with self.assertRaises(ValueError):plan([6678166.,0,0],[0,7700.,0],0.,lambda t:dict(velocity_m_s=[0,17700.,0]),12000.,1.,3000.,3.986e14,6378166.,.001)

if __name__=='__main__':unittest.main()

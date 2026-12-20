import copy,json,math,unittest
from pathlib import Path
from cm_approach_plan import coast,transfer,solve_linear
from kepler_reference import propagate

class ApproachPlanTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        r=json.loads(Path('validation/cm-terminal-braking-v11.json').read_text());cls.p=r['plant'];a=r['terminal_braking']['rcs_trim']['final_target'];cls.config=cls.p['configuration']
        radius=math.hypot(*a['position_m']);mu=cls.config['mu_m3_s2']*(1+1.5*cls.config['gravity']['j2']*(cls.config['radius_m']/radius)**2)
        cls.target=staticmethod(lambda t:propagate(a['position_m'],a['velocity_m_s'],t-cls.p['seconds'],mu))
        cls.state=coast(cls.p,600.,cls.config);cls.plan=transfer(cls.state,cls.p['seconds']+600,cls.p['mass_kg'],cls.target,cls.config,3000.)
    def test_converges_without_overwriting_inputs_or_reserve(self):
        self.assertLess(self.plan['iterations'][-1]['position_error_m'],.05)
        self.assertLess(self.plan['iterations'][-1]['velocity_error_m_s'],.0001)
        self.assertLess(self.plan['propellant_kg'],3*(self.p['sps']['fuel_kg']-100))
        before=copy.deepcopy(self.state);coast(self.state,10.,self.config);self.assertEqual(before,self.state)
    def test_distributed_finite_burns_bound_estimate_error(self):
        state=self.state;mass=self.p['mass_kg'];exhaust=self.config['sps']['isp_s']*9.80665;thrust=self.config['sps']['thrust_n']
        for index in ('first','second'):
            delta=self.plan[index+'_delta_m_s'];unit=[x/math.hypot(*delta) for x in delta];duration=self.plan[index+'_duration_s'];dt=duration/200
            for _ in range(200):
                state=coast(state,dt/2,self.config);after=mass-thrust/exhaust*dt;dv=exhaust*math.log(mass/after)
                state=dict(position_m=state['position_m'],velocity_m_s=[v+dv*u for v,u in zip(state['velocity_m_s'],unit)]);state=coast(state,dt/2,self.config);mass=after
            state=coast(state,3000.-duration if index=='first' else 20.,self.config)
        expected=self.plan['target'];position=[expected['position_m'][0]-1000.,*expected['position_m'][1:]]
        self.assertLess(math.dist(state['position_m'],position),100.)
        self.assertLess(math.dist(state['velocity_m_s'],expected['velocity_m_s']),.1)
    def test_invalid_envelopes_and_singular_shooting_fail(self):
        for duration in (0.,899.,3601.,float('nan')):
            with self.assertRaises(ValueError):transfer(self.state,0.,12000.,self.target,self.config,duration)
        with self.assertRaises(ValueError):solve_linear([[0.,0.],[0.,0.]],[1.,1.])

if __name__=='__main__':unittest.main()

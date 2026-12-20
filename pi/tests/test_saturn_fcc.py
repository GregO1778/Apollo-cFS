import copy
import math
import unittest
from saturn_fcc import AnalogFilter,FlightControlComputer,RateLimitedActuator


def lowpass(w=5.8,z=.5):
    return dict(numerator=[0,0,w*w],denominator=[1,2*z*w,w*w])


def configuration():
    return dict(banks={'SIC':{a:dict(attitude_gain=.5,rate_gain_s=-.5,
                attitude_sections=[lowpass()],rate_sections=[lowpass()]) for a in ('roll','pitch','yaw')}},
                initial_bank='SIC',state_on_select='retain',provenance='Synthetic three-axis fixture; 1969 preliminary pitch/yaw filter structure, not AS-512 gains')


class SaturnFccTests(unittest.TestCase):
    def test_published_preliminary_filter_against_analytic_step(self):
        # NASA 19690018640 Appendix A preliminary filter: wn=5.8, zeta=.5.
        # This comparison does not turn a preliminary 1969 study into AS-512 data.
        f=AnalogFilter([lowpass()]);w=5.8;z=.5;wd=w*math.sqrt(1-z*z)
        for i in range(300):
            got=f.step(.02,1);t=(i+1)*.02
            expected=1-math.exp(-z*w*t)*(math.cos(wd*t)+z*w/wd*math.sin(wd*t))
            self.assertAlmostEqual(got,expected,delta=2e-9)

    def test_cascade_integrates_intermediate_states_without_sample_delay(self):
        w=4.;section=dict(numerator=[0,w,w*w],denominator=[1,2*w,w*w])
        f=AnalogFilter([section,section])
        for i in range(100):
            got=f.step(.02,1);t=(i+1)*.02
            self.assertAlmostEqual(got,1-(1+w*t)*math.exp(-w*t),delta=2e-9)

    def test_direct_feedthrough_and_independent_attitude_rate_paths(self):
        c=configuration()
        for axis in c['banks']['SIC'].values():axis.update(attitude_sections=[],rate_sections=[])
        f=FlightControlComputer(c)
        self.assertEqual(f.step(.01,[1,2,3],[2,3,4]),[-.5,-.5,-.5])
        f.step(.01,[0,0,0],[0,0,0]);self.assertEqual(f.output,[0,0,0])

    def test_axis_independence_and_atomic_rejection(self):
        f=FlightControlComputer(configuration());out=f.step(.02,[0,1,0],[0,0,0])
        self.assertEqual(out[0],0);self.assertGreater(out[1],0);self.assertEqual(out[2],0)
        before=f.snapshot()
        for dt,e in ((.021,[0,0,0]),(0,[0,0,0]),(.02,[0,float('nan'),0])):
            with self.assertRaises(ValueError):f.step(dt,e,[0,0,0])
            self.assertEqual(f.snapshot(),before)
        with self.assertRaises(ValueError):f.select('not-an-existing-bank')
        self.assertEqual(f.snapshot(),before)

    def test_filter_bank_switch_policy_is_explicit(self):
        for policy in ('retain','reset'):
            c=configuration();c['banks']['SII']=copy.deepcopy(c['banks']['SIC']);c['state_on_select']=policy
            f=FlightControlComputer(c);f.step(.02,[1,1,1],[0,0,0]);prior=f.snapshot()['filter_states']['SIC']
            f.select('SII');f.step(.02,[0,0,0],[0,0,0]);f.select('SIC')
            current=f.snapshot()['filter_states']['SIC']
            if policy=='retain':self.assertEqual(current,prior)
            else:self.assertTrue(all(x==0 for axis in current.values() for values in axis.values() for x in values))
            self.assertEqual(len(f.switches),2)
            f.select('SIC');self.assertEqual(len(f.switches),2)

    def test_unstable_and_missing_filter_data_rejected(self):
        for den in ([1,0,1],[1,1,-1],[2,1,1],[1,10000,1]):
            with self.assertRaises(ValueError):AnalogFilter([dict(numerator=[0,0,1],denominator=den)])
        c=configuration();del c['banks']['SIC']['roll']['rate_sections']
        with self.assertRaises(ValueError):FlightControlComputer(c)

    def test_actuator_slew_lag_stops_and_refinement(self):
        config=dict(time_constant_s=.1,rate_limit_rad_s=.2,angle_limit_rad=.1,initial_rad=0,provenance='Synthetic actuator')
        a=RateLimitedActuator(config);b=RateLimitedActuator(config)
        for i in range(100):
            prior=a.angle;a.step(.02,1)
            self.assertLessEqual(a.angle-prior,.004+1e-15)
            b.step(.01,1);b.step(.01,1)
            self.assertAlmostEqual(a.angle,b.angle,places=14)
            t=(i+1)*.02
            expected=.2*t if t<=.4 else .1-.02*math.exp(-(t-.4)/.1)
            self.assertAlmostEqual(a.angle,expected,places=14)
        self.assertLessEqual(a.angle,.1)
        for _ in range(200):a.step(.02,-1)
        self.assertGreaterEqual(a.angle,-.1)
        before=a.angle
        with self.assertRaises(ValueError):a.step(.02,float('nan'))
        self.assertEqual(a.angle,before)


if __name__=='__main__':unittest.main()

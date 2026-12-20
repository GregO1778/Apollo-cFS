import copy,unittest
from saturn_propulsion import SaturnPropulsion,bench_configuration
from saturn_propulsion_acceptance import advance_to
from saturn_fcc import RateLimitedActuator
from saturn_mixture import MixtureControl
from sivb_start_preparation import SivbStartPreparation,engineering_configuration

class SupplyFaultTests(unittest.TestCase):
    def test_engine_power_blocks_thrust_and_produces_pressure_feedback(self):
        c=bench_configuration();c['stages']['SIC']['engine_power']=dict(powered=False,failed=False,provenance='Estimated fail-closed main supply')
        p=SaturnPropulsion(c);p.ground_ignite();p.stages['SIC']['cutoff_enabled']=True;advance_to(p,.1)
        self.assertEqual(p.stages['SIC']['burned'],0);self.assertTrue(all(p.stages['SIC']['commands']))
        self.assertTrue(p.stages['SIC']['engine_out_sent']);self.assertEqual(len(p.inputs),1)
        p.stages['SIC']['engine_power']['powered']=True;advance_to(p,1.)
        self.assertGreater(p.stages['SIC']['burned'],0);self.assertFalse(p.stages['SIC']['engine_out_sent'])
    def test_feed_failure_reports_physical_pressure_loss_and_recovery(self):
        c=bench_configuration();c['start_preparation']=engineering_configuration()
        p=SaturnPropulsion(c);s=p.stages['SIVB'];s['commands']=[True];s['starts']=1;s['cutoff_enabled']=True
        p.start_preparation.command(0o151,0)
        def advance(target):
            while p.seconds<target-1e-10:p.advance(min(target,p.seconds+.02),longitudinal_specific_acceleration_m_s2=.002)
        advance(.2);self.assertFalse(s['engine_out_sent']);self.assertGreater(s['fractions'][0],.5)
        p.start_preparation.hardware['failed'].append('prevalves_open')
        advance(.22);self.assertFalse(s['engine_out_sent'])
        advance(1.);self.assertTrue(s['engine_out_sent']);self.assertTrue(s['commands'][0])
        self.assertEqual(p.inputs[-1]['level'],1)
        p.start_preparation.hardware['failed'].clear()
        advance(1.2);self.assertFalse(s['engine_out_sent']);self.assertEqual(p.inputs[-1]['level'],0)

    def test_servo_fault_holds_physical_position(self):
        c=dict(time_constant_s=.1,rate_limit_rad_s=.1,angle_limit_rad=.2,initial_rad=0.,provenance='Estimated fail-in-place actuator',hardware=dict(powered=False,failed=False))
        a=RateLimitedActuator(c);self.assertEqual(a.step(.02,.1),0)
        a.hardware['powered']=True;self.assertGreater(a.step(.02,.1),0)
        a.hardware['failed']=True;before=a.angle;self.assertEqual(a.step(.02,-.1),before)
    def test_feed_contacts_keep_command_and_actual_separate(self):
        c=engineering_configuration();c['hardware']=dict(powered=True,failed=['prevalves_open','fuel_pump','recharge']);p=SivbStartPreparation(c)
        p.command(0o151,0);p.command(0o15,0);self.assertTrue(p.prevalves_open);self.assertFalse(p.actual('prevalves_open'))
        with self.assertRaisesRegex(ValueError,'prevalves'):p.start()
        p.advance(.02,.002);self.assertLess(p.chill[1],p.chill[0]);self.assertEqual(p.starts,0)
    def test_mixture_fault_holds_position_but_retains_command(self):
        point=dict(engine_thrust_n=100.,engine_flow_kg_s=1.,mixture_ratio=5.5)
        c=dict(initial='high',high=point,low=dict(point,mixture_ratio=4.8),transition_s=.1,provenance='Estimated fail-in-place mixture valve',hardware=dict(powered=False,failed=False))
        m=MixtureControl(c);m.command(0o124,0);m.advance(.02);self.assertEqual(m.mode,'low');self.assertEqual(m.low_fraction,0)
        m.set_power(True);m.advance(.04);self.assertGreater(m.low_fraction,0)
        m.hardware['failed']=True;before=m.low_fraction;m.advance(.06);self.assertEqual(m.low_fraction,before)

if __name__=='__main__':unittest.main()

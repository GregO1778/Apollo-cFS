import copy,unittest
from ags_atca import AgsAtca,estimate
from lunar_environment import LunarEnvironment
from test_rcs_actuators import jet,config,vehicle,lm

class AtcaTests(unittest.TestCase):
    def setup_vehicle(self):
        c=vehicle();c['ags_atca']=estimate();c['rcs']=config([jet(),jet('opposite',2,[-1,0,0],[0,-1,0])])
        return LunarEnvironment(c)
    def state(self,sign=1):
        p=[0]*17;p[10]=32768 if sign>0 else (0o400000|32768)
        return lm(channel30=0o1000,ags_ports=p)
    def test_original_error_word_sign_drives_physical_torque(self):
        for sign in (-1,1):
            m=self.setup_vehicle();m.rcs.jets.extend([])
            # The two-jet fixture has positive torque only: negative demand must not fire it.
            m.step(.02,0o777777,self.state(sign))
            self.assertEqual(m.rate[2]>0,sign>0)
            self.assertEqual(m.rcs.fuel<10,sign>0)
            self.assertAlmostEqual(m.ags_atca.error[2],sign*.26179938/4)
    def test_original_erout_sign_magnitude_and_negative_zero(self):
        a=AgsAtca(estimate());m=self.setup_vehicle()
        # FP8 EROUT: LDQ MS; STQ EX for negative; ABS/DVP; ADZ EX.
        # yaAGS OUT6001/2/4 masks the low eight bits without changing sign.
        ports=[0]*17;ports[8:11]=[0o400000,0o400400,0o000400]
        a.commands(0,ports,[0.,0.,0.],m.rcs.jets,True,0o77777)
        self.assertEqual(a.error[0],0.)
        self.assertAlmostEqual(a.error[1],-.26179938/512)
        self.assertAlmostEqual(a.error[2],.26179938/512)
        self.assertLess(max(abs(x) for x in a.error),.001)

    def test_pgns_ownership_cannot_receive_backup_words(self):
        m=self.setup_vehicle();s=self.state();s['channel30']=0
        m.step(.02,0o777777,s);self.assertEqual(m.rcs.fuel,10)
    def test_fault_inhibits_and_missing_source_rejected(self):
        m=self.setup_vehicle();m.ags_atca.config['failed']=True;m.step(.02,0o777777,self.state());self.assertEqual(m.rcs.fuel,10)
        m=self.setup_vehicle();s=self.state();del s['ags_ports']
        with self.assertRaises(ValueError):m.step(.02,0o777777,s)
    def test_ags_auto_interlock_gates_engine_but_not_attitude_hold(self):
        m=self.setup_vehicle();m.engine_control='selected';s=self.state();before=m.fuel
        m.step(.02,0o775777,s)
        self.assertEqual(m.fuel,before);self.assertGreater(m.rcs.burned,0)
        m.ags_atca.config['mode_control']='auto';m.step(.02,0o775777,s)
        self.assertLess(m.fuel,before)
        m.ags_atca.config['mode_control']='attitude_hold';before=m.fuel
        m.step(.02,0o775777,s);self.assertEqual(m.fuel,before)
        s['channel30']=0;s['channel11']=0o10000;m.step(.02,0o777777,s)
        self.assertLess(m.fuel,before) # PGNS does not depend on AGS mode switch.

    def test_ags_hold_clears_maintained_ascent_command(self):
        from test_propulsion_separation import fixture,state
        from test_ascent_engine import engine_config
        from test_mass_properties import config as mass_config,diag
        c=mass_config();c['body_rate_rad_s']=[0,0,0];c['rcs']=config();c['ags_atca']=estimate()
        c['rigid_body']['inertia_kg_m2']=diag(1614)
        c['attached_stage']['rigid_separation']['retained_inertia_kg_m2']=diag(1110)
        c['ascent_engine']=dict(engine_config(),command_acquisition='maintained_on')
        m=LunarEnvironment(c);s=dict(state(False),channel5=0,channel6=0,ags_ports=[0]*17)
        m.step(.02,0o777777,s);m.separate();s['channel30']=0o1000
        m.ags_atca.config['mode_control']='auto';m.step(.02,0o775777,s)
        self.assertTrue(m.ascent_engine.maintained_on);self.assertGreater(m.ascent_engine.force,0)
        m.ags_atca.config['mode_control']='attitude_hold';m.step(.02,0o777777,s)
        self.assertFalse(m.ascent_engine.maintained_on);self.assertEqual(m.ascent_engine.force,0)
        m.ags_atca.config['mode_control']='auto';before=m.fuel;m.step(.02,0o777777,s)
        self.assertEqual(m.fuel,before) # No stale positive-ON latch after reacquisition.

    def test_rate_feedback_damps_and_hold_prevents_short_pulse(self):
        a=AgsAtca(estimate());m=self.setup_vehicle();p=self.state()['ags_ports']
        self.assertEqual(a.commands(0,p,[0,0,0],m.rcs.jets,True,0o77777),[3,0])
        self.assertEqual(a.commands(.02,p,[0,0,1],m.rcs.jets,True,0o77777),[3,0])
        self.assertEqual(a.commands(.04,p,[0,0,1],m.rcs.jets,True,0o77777),[0,0])

if __name__=='__main__':unittest.main()

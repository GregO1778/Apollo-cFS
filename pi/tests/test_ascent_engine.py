import copy
import unittest
from ascent_engine import AscentEngine
from lunar_environment import LunarEnvironment
from test_propulsion_separation import fixture, state

def engine_config(control='selected'):
    return dict(thrust_n=15000,isp_s=300,control=control,provenance='Synthetic ascent bench; not flight calibration')

class AscentEngineTests(unittest.TestCase):
    def test_requires_new_off_after_connection(self):
        e=AscentEngine(engine_config())
        e.step(.02,0o777777,state(False),True,10,False)
        self.assertEqual(e.step(.02,0o777777,state(),True,10,True),(0,0))
        e.step(.02,0o777777,state(False),True,10,True)
        self.assertEqual(e.step(.02,0o777777,state(),True,10,True)[0],15000)

    def test_off_and_conflict_dominate(self):
        e=AscentEngine(engine_config());s=state();s['channel11']=0o30000
        self.assertEqual(e.step(.02,0o777777,s,True,10,True)[0],0)
        self.assertFalse(e.ready);self.assertTrue(e.conflicting)
        e.step(.02,0o777777,state(False),True,10,True)
        self.assertEqual(e.step(.02,0o777777,s,True,10,True)[0],0)

    def test_arm_and_master_gates(self):
        e=AscentEngine(engine_config());e.step(.02,0o777777,state(False),True,10,True)
        self.assertEqual(e.step(.02,0o777777,state(),False,10,True)[0],0)
        s=state();s['channel30']=4
        self.assertEqual(e.step(.02,0o777777,s,True,10,True)[0],0)
        self.assertEqual(e.step(.02,0o777777,state(),True,10,True)[0],15000)

    def test_authority_change_needs_new_acquisition(self):
        e=AscentEngine(engine_config());e.step(.02,0o777777,state(False),True,10,True)
        s=state();s['channel30']=0o1000
        self.assertEqual(e.step(.02,0o775777,s,True,10,True)[0],0)
        e.step(.02,0o776777,s,True,10,True)
        self.assertEqual(e.step(.02,0o775777,s,True,10,True)[0],15000)
        self.assertEqual(e.authority,'ags')
        self.assertEqual(e.step(.02,0o775777,state(),True,10,True)[0],0)

    def test_fixed_authority_cannot_bypass_selection(self):
        for authority in ('pgns','ags'):
            e=AscentEngine(engine_config(authority));s=state(False)
            s['channel30']=0o1000 if authority=='ags' else 0
            e.step(.02,0o776777,s,True,10,True)
            s['channel30']^=0o1000;s['channel11']=0o10000
            self.assertEqual(e.step(.02,0o775777,s,True,10,True)[0],0)
            self.assertFalse(e.ready)

    def test_partial_fuel_and_empty_tank(self):
        e=AscentEngine(engine_config());e.step(.02,0o777777,state(False),True,1e-6,True)
        force,burn=e.step(.02,0o777777,state(),True,1e-6,True)
        self.assertAlmostEqual(force*.02,1e-6*300*9.80665);self.assertAlmostEqual(burn,1e-6)
        self.assertEqual(e.step(.02,0o777777,state(),True,0,True),(0,0))

    def test_invalid_steps_are_atomic(self):
        e=AscentEngine(engine_config());before=copy.deepcopy(e.snapshot())
        for dt,fuel,s in [(float('nan'),1,state()),(.02,-1,state()),(.02,1,{})]:
            with self.assertRaises(ValueError):e.step(dt,0o777777,s,True,fuel,True)
            self.assertEqual(e.snapshot(),before)

    def test_invalid_config(self):
        for key,value in [('thrust_n',True),('isp_s',float('inf')),('provenance',''),('control','manual')]:
            c=engine_config();c[key]=value
            with self.assertRaises(ValueError):AscentEngine(c)

    def test_vehicle_handover_only_burns_retained_fuel(self):
        c=fixture(0);c['ascent_engine']=engine_config();m=LunarEnvironment(c)
        m.step(.02,0o777777,state(False));self.assertFalse(m.ascent_engine.ready)
        m.separate();dps=copy.deepcopy(m.descent_engine.snapshot())
        m.step(.02,0o777777,state());self.assertEqual(m.fuel,10)
        m.step(.02,0o777777,state(False));m.step(.02,0o777777,state())
        self.assertTrue(m.engine);self.assertLess(m.fuel,10);self.assertEqual(m.stage.fuel,0)
        self.assertEqual(m.descent_engine.snapshot(),dps);self.assertGreater(m.pipa[2].total,0)
        self.assertTrue(m.snapshot()['propulsion_attachment']['ascent_engine_available'])

    def test_invalid_vehicle_combination(self):
        c=fixture(0);c['ascent_engine']=engine_config();c.pop('attached_stage')
        with self.assertRaisesRegex(ValueError,'stage-owned'):LunarEnvironment(c)
        from descent_acceptance import configuration
        c=fixture(0);c['ascent_engine']=engine_config();c['rigid_body']=configuration()['rigid_body']
        with self.assertRaisesRegex(ValueError,'variable mass'):LunarEnvironment(c)

    def test_browser_controller_retains_handover_between_steps(self):
        import uuid
        from cfs_live import LiveCfs
        from test_cfs_live import FakeBridge
        b=FakeBridge();controller=LiveCfs(lambda:b)
        def command(name,**kwargs):
            r=controller.command(dict(command=name,request_id=str(uuid.uuid4()),session_id=controller.session_id,revision=controller.revision,**kwargs))
            self.assertTrue(r['ok'],r.get('error'));return r['state']
        try:
            command('connect');b.states['LM']['state'].update(state())
            c=fixture(0);c['ascent_engine']=engine_config()
            command('vehicle',configuration=c);command('separate')
            self.assertEqual(command('step',seconds=.02)['vehicle']['fuel_kg'],10)
            b.states['LM']['state'].update(state(False));command('step',seconds=.02)
            b.states['LM']['state'].update(state())
            self.assertTrue(command('step',seconds=.02)['vehicle']['engine_on'])
        finally:controller.close()

class AscentDelayTests(unittest.TestCase):
    def test_published_delays_and_partition_independent_impulse(self):
        from lm_control_data import ascent_engine_configuration
        results=[]
        for dt in (.02,.005):
            e=AscentEngine(ascent_engine_configuration())
            e.step(dt,0o777777,state(False),True,100,True)
            impulse=0.
            for _ in range(round(.5/dt)):
                impulse+=e.step(dt,0o777777,state(),True,100,True)[0]*dt
            self.assertAlmostEqual(impulse,15568.8*(.5-.382),places=7)
            for _ in range(round(.2/dt)):
                impulse+=e.step(dt,0o777777,state(False),True,100,True)[0]*dt
            self.assertAlmostEqual(impulse,15568.8*(.5-.382+.1),places=7)
            results.append(impulse)
        self.assertAlmostEqual(*results,places=7)
    def test_standalone_ascent_vehicle_uses_aps_and_its_own_fuel(self):
        from lm_control_data import ascent_engine_configuration
        c=dict(initial_propulsion='ascent',ascent_engine=ascent_engine_configuration(),
               main_engine_control='pgns',armed=True,fuel_kg=10)
        m=LunarEnvironment(c)
        m.step(.02,0o777777,state(False))
        for _ in range(30):m.step(.02,0o777777,state())
        self.assertTrue(m.engine);self.assertLess(m.fuel,10)
        self.assertAlmostEqual(10-m.fuel,m.ascent_engine.burned)
        self.assertTrue(m.propulsion_detached);self.assertFalse(m.separated)
        for extra in ({'attached_mass_kg':100},{'initial_propulsion':'bad'},{'ascent_engine':None}):
            invalid={**c,**extra}
            with self.assertRaises(ValueError):LunarEnvironment(invalid)
    def test_cancelled_start_has_no_delayed_ignition(self):
        from lm_control_data import ascent_engine_configuration
        e=AscentEngine(ascent_engine_configuration());e.step(.02,0o777777,state(False),True,100,True)
        for _ in range(10):e.step(.02,0o777777,state(),True,100,True)
        for _ in range(30):self.assertEqual(e.step(.02,0o777777,state(False),True,100,True)[0],0)
        self.assertIsNone(e.pending_transition)
    def test_disconnect_removes_pending_and_active_force(self):
        from lm_control_data import ascent_engine_configuration
        e=AscentEngine(ascent_engine_configuration());e.step(.02,0o777777,state(False),True,100,True)
        for _ in range(30):e.step(.02,0o777777,state(),True,100,True)
        self.assertGreater(e.force,0)
        self.assertEqual(e.step(.02,0o777777,state(),True,100,False)[0],0)
        self.assertFalse(e.valve_enabled);self.assertIsNone(e.pending_transition)
if __name__=='__main__':unittest.main()


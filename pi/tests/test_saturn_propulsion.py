import copy,math,unittest
from saturn_propulsion import SaturnPropulsion,bench_configuration
from saturn_propulsion_acceptance import native,advance_to


class SaturnPropulsionTests(unittest.TestCase):
    def test_analytic_startup_flow_and_impulse(self):
        p=SaturnPropulsion(bench_configuration());p.ground_ignite();p.advance(.02)
        expected=5*(.02-.1*(-math.expm1(-.2)))
        self.assertAlmostEqual(p.snapshot()['consumed_mass_kg'],expected,places=12)
        self.assertAlmostEqual(p.snapshot()['impulse_ns'],1000*expected,places=10)
        self.assertAlmostEqual(p.initial_mass-p.mass,expected,places=10)

    def test_missing_invalid_and_overflowing_parameters(self):
        for value in [float('nan'),float('inf'),-1,0,True]:
            c=bench_configuration();c['stages']['SIC']['rise_s']=value
            with self.assertRaises(ValueError):SaturnPropulsion(c)
        c=bench_configuration();c['stages']['SIC']['mixture_ratio']=1e308
        with self.assertRaises(ValueError):SaturnPropulsion(c)
        c=bench_configuration();c['stages']['SIC']['engine_out_fraction']=1
        with self.assertRaises(ValueError):SaturnPropulsion(c)

    def test_propellant_limit_never_overdraws_either_tank(self):
        c=bench_configuration();c['stages']['SIC']['fuel_kg']=.0001
        p=SaturnPropulsion(c);p.ground_ignite();p.advance(.02)
        s=p.stages['SIC']
        self.assertAlmostEqual(s['fuel'],0,places=12)
        self.assertAlmostEqual(s['oxidizer'],600-.0002,places=10)
        self.assertAlmostEqual(s['burned'],.0003,places=12)
        self.assertFalse(any(s['commands']));self.assertEqual(s['fractions'],[0.]*5)
        self.assertEqual(p.drain_inputs(),[])  # feedback is not armed

    def command(self,p,mask,address,cycle=100):
        advance_to(p,cycle*168/2048000)
        p.consume(dict(stage_mask=mask,address=address,cycle=cycle,sequence=p.sequence+1))

    def test_unarmed_separation_fault_is_atomic_and_latched(self):
        p=SaturnPropulsion(bench_configuration());before=p.mass
        with self.assertRaises(ValueError):self.command(p,0o2000000,0o157)
        self.assertTrue(p.stages['SIC']['attached']);self.assertEqual(p.mass,before)
        self.assertEqual(p.sequence,0)
        with self.assertRaises(ValueError):p.advance(.02)

    def test_powered_separation_and_event_gaps_rejected(self):
        p=SaturnPropulsion(bench_configuration());p.ground_ignite()
        self.command(p,0o2000000,0o143,100)
        with self.assertRaises(ValueError):self.command(p,0o2000000,0o157,101)
        self.assertTrue(p.stages['SIC']['attached'])
        p=SaturnPropulsion(bench_configuration());advance_to(p,100*168/2048000)
        with self.assertRaises(ValueError):
            p.consume(dict(stage_mask=0o2000000,address=0o143,cycle=100,sequence=2))
        self.assertEqual(p.stages['SIC']['armed'],set())

    def test_depletion_cannot_be_relabelled_as_original_cutoff(self):
        c=bench_configuration();c['stages']['SIC']['fuel_kg']=.0001
        p=SaturnPropulsion(c);p.ground_ignite();p.advance(.02)
        records=copy.deepcopy(p.stages['SIC']['shutdowns'])
        self.assertEqual(len(records),1)
        self.assertEqual(records[0]['reason'],'propellant_exhaustion')
        self.assertGreater(records[0]['seconds'],0);self.assertLess(records[0]['seconds'],.02)
        p._stop('SIC');self.assertEqual(p.stages['SIC']['shutdowns'],records)

    def test_cutoff_records_original_center_and_remaining_engine_authority(self):
        p=SaturnPropulsion(bench_configuration());p.ground_ignite();p.advance(.02)
        p._stop('SIC',center=True);p._stop('SIC',reason='level_sensor')
        a,b=p.stages['SIC']['shutdowns']
        self.assertEqual((a['reason'],a['engines']),('selector',[0]))
        self.assertEqual((b['reason'],b['engines']),('level_sensor',[1,2,3,4]))
        self.assertEqual(a['burn_number'],1);self.assertGreater(b['fuel_kg'],0)

    def test_upper_stage_ignition_requires_separation(self):
        p=SaturnPropulsion(bench_configuration())
        with self.assertRaises(ValueError):self.command(p,0o4000000,0o34)
        self.assertFalse(any(p.stages['SII']['commands']))

    def test_unknown_function_is_reported_not_claimed_modeled(self):
        p=SaturnPropulsion(bench_configuration());self.command(p,0o40000000,0o42)
        self.assertEqual(p.snapshot()['unmodeled_selector_functions'],{'IU/042':1})

    def test_engine_out_feedback_emitted_once_after_depletion(self):
        c=bench_configuration();c['stages']['SIC']['fuel_kg']=.001
        p=SaturnPropulsion(c);p.ground_ignite();self.command(p,0o2000000,0o23,1)
        advance_to(p,.1)
        rows=p.drain_inputs();self.assertEqual(len(rows),1);self.assertEqual(rows[0]['bit'],18)
        advance_to(p,.2);self.assertEqual(p.drain_inputs(),[])

    def test_restart_clears_held_engine_out_after_pressure_recovers(self):
        p=SaturnPropulsion(bench_configuration())
        self.command(p,0o2000000,0o143,100)
        self.command(p,0o2000000,0o157,101)
        self.command(p,0o4000000,0o77,1000)
        self.command(p,0o4000000,0o2,1001)
        self.command(p,0o10000000,0o23,2000)
        self.command(p,0o40000000,0o163,2001)
        self.command(p,0o10000000,0o115,10000)
        advance_to(p,1.5)
        self.assertEqual([r['level'] for r in p.drain_inputs()],[1])
        self.assertTrue(p.stages['SIVB']['engine_out_sent'])
        self.command(p,0o10000000,0o23,20000)
        self.assertTrue(p.stages['SIVB']['engine_out_sent'])
        self.assertEqual(p.drain_inputs(),[])
        p.advance(p.seconds+.02)
        rows=p.drain_inputs()
        self.assertEqual([(r['bit'],r['level']) for r in rows],[(17,0)])
        self.assertFalse(p.stages['SIVB']['engine_out_sent'])
        self.assertEqual(p.stages['SIVB']['starts'],2)
        p.advance(p.seconds+.02)
        self.assertEqual(p.drain_inputs(),[])

    def test_delayed_redundant_separation_and_mass_accounting(self):
        p=SaturnPropulsion(bench_configuration())
        self.command(p,0o2000000,0o143,100)
        self.command(p,0o2000000,0o156,101)
        self.command(p,0o2000000,0o157,102)
        due=p.stages['SIC']['separation_due'];self.assertTrue(p.stages['SIC']['attached'])
        self.command(p,0o2000000,0o122,103)
        advance_to(p,due+.001)
        self.assertFalse(p.stages['SIC']['attached']);self.assertEqual(p.released_mass,1000)
        self.assertEqual(p.mass+p.released_mass,p.initial_mass)
        self.assertEqual(sum(e['kind']=='separated' for e in p.events),1)

    def test_step_refinement_preserves_integrated_flow(self):
        a=SaturnPropulsion(bench_configuration());b=SaturnPropulsion(bench_configuration())
        a.ground_ignite();b.ground_ignite()
        for i in range(50):a.advance((i+1)*.02)
        for i in range(100):b.advance((i+1)*.01)
        self.assertAlmostEqual(a.snapshot()['consumed_mass_kg'],b.snapshot()['consumed_mass_kg'],places=11)
        self.assertAlmostEqual(a.snapshot()['impulse_ns'],b.snapshot()['impulse_ns'],places=8)

    def test_larger_tank_changes_original_stage_transition(self):
        base=native();config=bench_configuration()
        config['stages']['SIC']['fuel_kg']+=30
        config['stages']['SIC']['oxidizer_kg']+=60
        changed=native(config)
        self.assertGreater(changed['feedback'][0]['seconds']-base['feedback'][0]['seconds'],20)
        first=lambda r:next(e['seconds'] for e in r['plant']['events'] if e['kind']=='separated' and e['stage']=='SIC')
        self.assertGreater(first(changed)-first(base),20)

    def test_original_program_stages_on_generated_feedback(self):
        r=native();self.assertTrue(r['passed'])
        self.assertEqual([i['bit'] for i in r['feedback']],[18,19,17])
        self.assertFalse(r['plant']['stages']['SIC']['attached'])
        self.assertFalse(r['plant']['stages']['SII']['attached'])
        self.assertTrue(r['plant']['stages']['SIVB']['attached'])
        self.assertTrue(all(s['starts'] for s in r['plant']['stages'].values()))
        self.assertTrue(r['plant']['aft_interstage_released'])
        self.assertFalse(r['full_launch_validated'])

if __name__=='__main__':unittest.main()

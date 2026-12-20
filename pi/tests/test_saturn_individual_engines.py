import copy,math,unittest
from saturn_propulsion import SaturnPropulsion,bench_configuration
from saturn_flight_fixture import configuration
from saturn_flight import SaturnFlight


def configured():
    c=bench_configuration();s=c['stages']['SIC']
    s['engines']=[dict(engine_thrust_n=1000.+i*100,engine_flow_kg_s=1.+i/10,
        mixture_ratio=1.+i/2,rise_s=.1+i/50,fall_s=.2+i/50) for i in range(5)]
    return c


class IndividualEnginesTests(unittest.TestCase):
    def test_different_startups_obey_independent_integrals(self):
        c=configured();p=SaturnPropulsion(c);p.ground_ignite();p.advance(.02);s=p.stages['SIC']
        fuel=oxidizer=impulse=0.
        for i,e in enumerate(c['stages']['SIC']['engines']):
            integral=.02-e['rise_s']*(1-math.exp(-.02/e['rise_s']))
            flow=integral*e['engine_flow_kg_s'];fuel+=flow/(1+e['mixture_ratio'])
            oxidizer+=flow*e['mixture_ratio']/(1+e['mixture_ratio']);impulse+=integral*e['engine_thrust_n']
            self.assertAlmostEqual(s['engine_impulse'][i],integral*e['engine_thrust_n'],places=11)
        self.assertAlmostEqual(s['fuel'],300-fuel);self.assertAlmostEqual(s['oxidizer'],600-oxidizer)
        self.assertAlmostEqual(s['impulse'],impulse);self.assertAlmostEqual(s['burned'],fuel+oxidizer)

    def test_either_tank_limits_all_engines_at_same_instant(self):
        for limiting in ('fuel','oxidizer'):
            c=configured();e=c['stages']['SIC']['engines'];c['stages']['SIC'][limiting+'_kg']=.001
            p=SaturnPropulsion(c);p.ground_ignite();p.stages['SIC']['fractions']=[1.]*5
            fuel_rate=sum(x['engine_flow_kg_s']/(1+x['mixture_ratio']) for x in e)
            ox_rate=sum(x['engine_flow_kg_s']*x['mixture_ratio']/(1+x['mixture_ratio']) for x in e)
            t=.001/(fuel_rate if limiting=='fuel' else ox_rate);p.advance(.02);s=p.stages['SIC']
            self.assertEqual(s[limiting],0)
            for i,x in enumerate(e):self.assertAlmostEqual(s['engine_impulse'][i],t*x['engine_thrust_n'],places=11)
            self.assertFalse(any(s['commands']));self.assertEqual(s['fractions'],[0.]*5)
            self.assertAlmostEqual(p.mass+s['burned'],p.initial_mass,places=9)

    def test_center_cutoff_preserves_other_engines(self):
        p=SaturnPropulsion(configured());p.ground_ignite();p.stages['SIC']['fractions']=[1.]*5;p._stop('SIC',center=True);p.advance(.02)
        s=p.stages['SIC'];self.assertLess(s['fractions'][0],1);self.assertEqual(s['fractions'][1:],[1.]*4)
        self.assertAlmostEqual(s['engine_impulse'][0],1000*.2*(1-math.exp(-.1)))
        self.assertAlmostEqual(s['engine_impulse'][1],1100*.02)

    def test_selector_cuts_configured_center_and_preserves_numbered_engines(self):
        for stage,address in (('SIC',0o77),('SII',0o157)):
            c=configured();c['stages'][stage]['center_engine_index']=4
            if stage=='SII':c['stages']['SII']['engines']=copy.deepcopy(c['stages']['SIC']['engines'])
            p=SaturnPropulsion(c);s=p.stages[stage]
            s['commands']=[True]*5;s['fractions']=[1.]*5
            mask=0o2000000 if stage=='SIC' else 0o4000000
            p.consume(dict(sequence=1,cycle=0,stage_mask=mask,address=address))
            self.assertEqual(s['commands'],[True]*5)  # consume commits a replacement state
            s=p.stages[stage]
            self.assertEqual(s['commands'],[True]*4+[False])
            p.advance(.02)
            for i,e in enumerate(c['stages'][stage]['engines']):
                duration=e['fall_s']*(-math.expm1(-.02/e['fall_s'])) if i==4 else .02
                self.assertAlmostEqual(s['engine_impulse'][i],e['engine_thrust_n']*duration)
            self.assertAlmostEqual(s['fuel']+s['oxidizer']+s['burned'],c['stages'][stage]['fuel_kg']+c['stages'][stage]['oxidizer_kg'])

    def test_invalid_center_indices_rejected(self):
        for stage in ('SIC','SII','SIVB'):
            count=1 if stage=='SIVB' else 5
            for index in (-1,count,True,1.,None):
                c=configured();c['stages'][stage]['center_engine_index']=index
                with self.assertRaises(ValueError):SaturnPropulsion(c)

    def test_permuting_engines_and_mounts_preserves_cutoff_dynamics(self):
        a=configuration();a['propulsion']=configured()
        b=copy.deepcopy(a);order=[1,2,3,4,0]
        b['propulsion']['stages']['SIC']['engines']=[copy.deepcopy(a['propulsion']['stages']['SIC']['engines'][i]) for i in order]
        b['propulsion']['stages']['SIC']['center_engine_index']=4
        b['engines']['SIC']=[copy.deepcopy(a['engines']['SIC'][i]) for i in order]
        x=SaturnFlight(a);y=SaturnFlight(b)
        for p in (x,y):
            p.ground_ignite()
            p.propulsion.consume(dict(sequence=1,cycle=0,stage_mask=0o2000000,address=0o77))
        for i in range(50):x.advance((i+1)*.02);y.advance((i+1)*.02)
        for u,v in zip(x.velocity,y.velocity):self.assertAlmostEqual(u,v,places=11)
        for u,v in zip(x.body.rate,y.body.rate):self.assertAlmostEqual(u,v,places=11)
        self.assertAlmostEqual(x.propulsion.mass,y.propulsion.mass,places=9)

    def test_equal_engines_reproduce_legacy_model(self):
        c=bench_configuration();d=copy.deepcopy(c)
        for s in d['stages'].values():s['engines']=[{k:s[k] for k in ('engine_thrust_n','engine_flow_kg_s','mixture_ratio','rise_s','fall_s')} for _ in range(1 if s is d['stages']['SIVB'] else 5)]
        a=SaturnPropulsion(c);b=SaturnPropulsion(d);a.ground_ignite();b.ground_ignite()
        for i in range(50):a.advance((i+1)*.02);b.advance((i+1)*.02)
        for k in ('fuel','oxidizer','impulse','burned'):self.assertAlmostEqual(a.stages['SIC'][k],b.stages['SIC'][k],places=8)

    def test_refinement_preserves_integrated_unequal_flow(self):
        a=SaturnPropulsion(configured());b=SaturnPropulsion(configured());a.ground_ignite();b.ground_ignite()
        for i in range(50):a.advance((i+1)*.02)
        for i in range(100):b.advance((i+1)*.01)
        for k in ('fuel','oxidizer','impulse','burned'):self.assertAlmostEqual(a.stages['SIC'][k],b.stages['SIC'][k],places=8)

    def test_invalid_rows_rejected(self):
        for change in ('count','nan','missing','overflow'):
            c=configured();e=c['stages']['SIC']['engines']
            if change=='count':e.pop()
            elif change=='nan':e[0]['engine_thrust_n']=float('nan')
            elif change=='missing':e[0].pop('rise_s')
            else:e[0]['engine_flow_kg_s']=1e308;e[0]['mixture_ratio']=1e308
            with self.assertRaises(ValueError):SaturnPropulsion(c)

    def test_unequal_engine_force_reaches_rigid_vehicle(self):
        c=configuration();c['propulsion']=configured();p=SaturnFlight(c);p.ground_ignite()
        for i in range(20):p.advance((i+1)*.02)
        self.assertGreater(math.hypot(*p.body.rate),0);self.assertGreater(p.velocity[0],0)
        self.assertAlmostEqual(sum(p.propulsion.stages['SIC']['engine_impulse']),p.propulsion.stages['SIC']['impulse'])

    def test_reference_is_not_mislabeled_flight_history(self):
        from as512_engine_reference import load
        r=load();self.assertFalse(r['flight_time_history']);self.assertEqual(len(r['si_rows']),5)
        self.assertAlmostEqual(r['si_rows'][0]['engine_flow_kg_s'],2595.45554114)
        self.assertNotIn('rise_s',r['si_rows'][0]);self.assertEqual(r['pdf_page'],71)


if __name__=='__main__':unittest.main()

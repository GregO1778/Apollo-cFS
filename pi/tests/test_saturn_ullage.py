import copy,json,math,unittest
from pathlib import Path
from saturn_ullage import SaturnUllage
from saturn_flight import SaturnFlight
from saturn_propulsion import SaturnPropulsion,bench_configuration


def configuration():return json.loads((Path(__file__).resolve().parents[1]/'scenarios/saturn-ullage-bench.json').read_text())


class UllageTests(unittest.TestCase):
    def test_selector_address_polarities_are_independent(self):
        u=SaturnUllage(configuration()['propulsion']['ullage']);u.command(0o136)
        self.assertEqual([e['command'] for e in u.engines],[True,False]);u.command(0o66);u.command(0o176)
        self.assertEqual([e['command'] for e in u.engines],[False,True]);u.command(0o46)
        self.assertEqual([e['command'] for e in u.engines],[False,False]);self.assertFalse(u.command(0o23))

    def test_start_and_shutdown_match_integrated_exponential(self):
        u=SaturnUllage(configuration()['propulsion']['ullage']);u.command(0o136);u.advance(.02)
        a=.02-.02*(1-math.exp(-1));fraction=1-math.exp(-1)
        self.assertAlmostEqual(u.impulse,a,places=14);u.command(0o176);u.advance(.02)
        self.assertAlmostEqual(u.impulse,a+fraction*.03*(1-math.exp(-.02/.03)),places=14)
        self.assertAlmostEqual(u.mass+u.burned,u.initial_mass,places=12)

    def test_empty_module_cannot_restart_or_borrow_other_tank(self):
        c=configuration()['propulsion']['ullage'];c[0]['propellant_kg']=1e-8
        u=SaturnUllage(c);u.command(0o136);u.advance(.02)
        self.assertEqual(u.engines[0]['propellant'],0);self.assertEqual(u.engines[1]['propellant'],2.)
        self.assertAlmostEqual(u.impulse,1e-5,places=14)
        with self.assertRaises(ValueError):u.command(0o136)

    def test_restart_response_and_refinement(self):
        a=SaturnUllage(configuration()['propulsion']['ullage']);b=copy.deepcopy(a)
        for u in (a,b):u.command(0o136)
        for _ in range(50):a.advance(.02)
        for _ in range(100):b.advance(.01)
        self.assertAlmostEqual(a.impulse,b.impulse,places=12)
        a.command(0o176);a.advance(.02);a.command(0o136);a.advance(.02)
        self.assertEqual(a.engines[0]['starts'],2);self.assertGreater(a.engines[0]['fraction'],0)

    def test_original_selector_reaches_propulsion_and_rigid_force(self):
        p=SaturnFlight(configuration());initial=p.properties['mass']
        p.consume_selector(dict(sequence=1,cycle=0,stage_mask=0o10000000,address=0o136))
        for i in range(50):p.advance((i+1)*.02)
        self.assertGreater(p.force[0],.99);self.assertLess(p.torque[2],-1.9)
        self.assertLess(p.properties['mass'],initial);self.assertAlmostEqual(p.properties['mass'],p.propulsion.mass)
        self.assertGreater(math.hypot(*p.body.rate),0)
        self.assertNotIn('SIVB/136',p.propulsion.unmodeled)
        self.assertGreater(p.propulsion.ullage.burned,0)

    def test_symmetric_pair_cancels_torque(self):
        p=SaturnFlight(configuration());p.propulsion.ullage.command(0o136);p.propulsion.ullage.command(0o66)
        for i in range(50):p.advance((i+1)*.02)
        self.assertGreater(p.force[0],1.99);self.assertEqual(p.body.rate,[0.,0.,0.])

    def test_module_mass_survives_lower_stage_release(self):
        p=SaturnFlight(configuration());p.propulsion.stages['SIC']['separation_due']=.01;p.advance(.02)
        self.assertIn('SIVB_APS1',p._masses());self.assertEqual(p.propulsion.ullage.mass,4.)
        self.assertAlmostEqual(p.properties['mass'],p.propulsion.mass)

    def test_bad_geometry_and_overflow_rejected(self):
        c=configuration();c['ullage_mounts'][0]['direction_body']=[2,0,0]
        with self.assertRaises(ValueError):SaturnFlight(c)
        c=configuration();c['propulsion']['ullage'][0]['flow_kg_s']=0
        with self.assertRaises(ValueError):SaturnFlight(c)
        c=configuration();c['propulsion']['ullage'].pop()
        with self.assertRaises(ValueError):SaturnFlight(c)


if __name__=='__main__':unittest.main()

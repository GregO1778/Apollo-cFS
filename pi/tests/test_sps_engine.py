import copy,math,unittest
from sps_engine import SpsEngine
from csm_rcs_vehicle import CsmRcsVehicle
from test_csm_rcs_vehicle import configuration as vehicle_configuration,word

def configuration():
    return dict(fuel_kg=10.,oxidizer_kg=20.,mixture_ratio=2.,thrust_n=1000.,isp_s=300.,rise_s=.1,fall_s=.2,
        engine_to_body=[1,0,0,0],location_body_m=[0,0,0],inertia_per_kg_m2=[[.1,0,0],[0,.1,0],[0,0,.1]],armed=True,provenance='Synthetic SPS component fixture')

class SpsTests(unittest.TestCase):
    def test_source_on_bit_and_separate_saturn_cutoff_bit(self):
        a=SpsEngine(configuration());b=SpsEngine(configuration())
        a.step(.02,0o10000,True);b.step(.02,0o30000,True)
        self.assertEqual(a.snapshot(),b.snapshot())
        c=SpsEngine(configuration());c.step(.02,0o20000,True);self.assertEqual(c.burned,0.)
        a.step(.02,0,True);self.assertFalse(a.command);self.assertGreater(a.fraction,0.)
    def test_start_and_decay_integrals_and_tank_balance(self):
        p=SpsEngine(configuration());area=1.-.1*(1-math.exp(-10))
        for _ in range(50):p.step(.02,0o10000,True)
        self.assertAlmostEqual(p.impulse,1000*area,places=9);self.assertAlmostEqual(p.mass+p.burned,30.,places=11)
        self.assertAlmostEqual(10-p.fuel,(20-p.oxidizer)/2,places=11)
        before=p.impulse;x=p.fraction
        for _ in range(50):p.step(.02,0,True)
        self.assertAlmostEqual(p.impulse-before,1000*x*.2*(1-math.exp(-5)),places=9)
    def test_finite_tanks_preserve_nonlimiting_residual(self):
        for limiting in ('fuel_kg','oxidizer_kg'):
            c=configuration();c[limiting]=.00001;p=SpsEngine(c);p.step(.02,0o10000,True)
            self.assertEqual(getattr(p,'fuel' if limiting=='fuel_kg' else 'oxidizer'),0.)
            self.assertGreater(getattr(p,'oxidizer' if limiting=='fuel_kg' else 'fuel'),1.)
            self.assertAlmostEqual(p.mass+p.burned,c['fuel_kg']+c['oxidizer_kg'],places=12)
            before=p.burned;p.step(.02,0o10000,True);self.assertEqual(p.burned,before)
    def test_authority_and_arming_inhibit(self):
        for arm,enabled in ((False,True),(True,False)):
            c=configuration();c['armed']=arm;p=SpsEngine(c);p.step(.02,0o10000,enabled);self.assertEqual(p.impulse,0.)
    def test_vehicle_conserves_mass_and_matches_rocket_equation(self):
        c=vehicle_configuration();c['sps']=configuration();p=CsmRcsVehicle(c);p.consume(word(1,0,0o10000,0o11),1000)
        for _ in range(100):p.step(.01)
        expected=300*9.80665*math.log(140/(140-p.sps.burned))
        self.assertAlmostEqual(p.velocity[0],expected,delta=1e-7)
        self.assertAlmostEqual(p.snapshot()['mass_kg']+p.sps.burned,140.,places=10)
        self.assertEqual(p.rcs.burned,0.)
    def test_timed_edges_offset_torque_and_surface_rollback(self):
        c=vehicle_configuration();c['sps']=configuration();c['sps']['location_body_m']=[0,1,0]
        p=CsmRcsVehicle(c);p.propagate([word(1,5,0o10000,0o11),word(2,15,0,0o11)],20,1000)
        self.assertLess(p.body.rate[2],0.);self.assertGreater(p.sps.burned,0.)
        c['position_m']=[1.01,0,0];c['velocity_m_s']=[-10,0,0];q=CsmRcsVehicle(c);q.consume(word(1,0,0o10000,0o11),1000);before=q.sps.snapshot()
        with self.assertRaises(ValueError):q.step(.02)
        self.assertEqual(q.sps.snapshot(),before)
    def test_invalid_input_preserves_state(self):
        p=SpsEngine(configuration());before=p.snapshot()
        for dt,w,e in ((.1,0,True),(.01,-1,True),(.01,0,1)):
            with self.assertRaises(ValueError):p.step(dt,w,e)
            self.assertEqual(p.snapshot(),before)

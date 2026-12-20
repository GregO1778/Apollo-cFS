import unittest,copy
from sivb_services import SivbServices,estimate
from sivb_lox_pressure import SivbLoxPressure,estimate as pressure
from saturn_propulsion import SaturnPropulsion
from saturn_flight_fixture import configuration
class ServiceTests(unittest.TestCase):
    def advance(self,p,n,f=0.):
        for _ in range(n):p.advance(p.seconds+.02,f)
    def test_finite_purge_and_restart_requirement(self):
        p=SivbServices(estimate());p.start()
        with self.assertRaises(ValueError):p.start()
        p.command(0o22,0);self.advance(p,1100)
        self.assertTrue(p.ready);self.assertAlmostEqual(p.helium+p.vented,p.config['helium_kg'])
        p.start();self.assertEqual(p.starts,2);self.assertEqual(p.charge,0)
    def test_first_burn_and_power_inhibit_coast_purge(self):
        for fault in ('first','power','valve','running'):
            p=SivbServices(estimate());p.command(0o22,0)
            if fault=='first':p.command(0o31,0)
            if fault=='power':p.config['powered']=False
            if fault=='valve':p.config['failed']=['purge_enabled']
            self.advance(p,20,1. if fault=='running' else 0.)
            self.assertEqual(p.vented,0)
    def test_bypass_changes_actual_pressurant_temperature_and_mass_demand(self):
        a=SivbServices(estimate());b=copy.deepcopy(a)
        for p in (a,b):p.command(0o161,0)
        a.command(0o31,0)
        self.advance(a,500,1.);self.advance(b,500,1.)
        self.assertGreater(a.temperature,b.temperature)
        pressures=[]
        for service in (a,b):
            q=SivbLoxPressure(pressure(1000));q.command(0o172,0);q.command(0o171,0)
            for i in range(100):q.advance((i+1)*.02,1000-(i+1)*2,service.temperature)
            pressures.append(q)
        self.assertLess(pressures[0].tank,pressures[1].tank)
    def test_temperature_mixing_conserves_flow_energy(self):
        q=SivbLoxPressure(pressure(1000));q.command(0o172,0);q.command(0o171,0)
        m=q.tank;t=q.temperature;q.advance(.02,900,300);moved=q.tank-m
        self.assertAlmostEqual(q.tank*q.temperature,m*t+moved*300,places=12)
    def test_exhaustion_stops_flow(self):
        c=estimate();c['helium_kg']=.00001;p=SivbServices(c);p.command(0o22,0);self.advance(p,100)
        self.assertEqual(p.helium,0);self.assertAlmostEqual(p.vented,c['helium_kg']);old=p.snapshot();self.advance(p,10);self.assertEqual(p.vented,old['vented_kg'])
    def test_vehicle_dry_mass_and_consumption_accounting(self):
        c=configuration()['propulsion'];c['stages']['SIVB']['services']=estimate();p=SaturnPropulsion(c);initial=p.mass
        p.consume(dict(sequence=1,cycle=0,stage_mask=0o10000000,address=0o22))
        for i in range(100):p.advance((i+1)*.02)
        self.assertAlmostEqual(initial-p.mass,p.external_consumed_mass,delta=1e-9)
        self.assertNotIn('SIVB/022',p.unmodeled);self.assertGreater(p.external_consumed_mass,0)
    def test_invalid_slice_leaves_state_unchanged(self):
        p=SivbServices(estimate());old=p.snapshot()
        for t,f in ((.03,0),(.01,float('nan')),(-1,0)):
            with self.assertRaises(ValueError):p.advance(t,f)
            self.assertEqual(old,p.snapshot())

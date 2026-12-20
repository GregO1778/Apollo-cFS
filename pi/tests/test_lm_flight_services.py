import copy,unittest
from lm_flight_services import LmFlightServices,estimate
from lunar_environment import LunarEnvironment
from test_lm_ces_staging import configuration
from test_propulsion_separation import state

class FlightServicesTests(unittest.TestCase):
    def test_transfer_precedes_deadface_and_keeps_clock_and_reserves(self):
        c=configuration();c['flight_services']=estimate();m=LunarEnvironment(c);s=state(False)
        for _ in range(10):m.step(.02,0o777777,s)
        self.assertTrue(m.separated);self.assertTrue(m.flight_services.detached)
        events=m.flight_services.events
        self.assertLess(next(e['seconds'] for e in events if e['event']=='ascent_supply_connected'),next(e['seconds'] for e in events if e['event']=='descent_supply_disconnected'))
        self.assertAlmostEqual(m.flight_services.seconds,m.elapsed);self.assertEqual(m.fuel,10)
        self.assertTrue(m.flight_services.aps_ready)

    def test_failed_transfer_or_ascent_supply_inhibits_release(self):
        for failure in ('transfer','ascent'):
            c=configuration();c['flight_services']=estimate()
            if failure=='transfer':c['flight_services']['transfer_failed']=True
            else:c['flight_services']['supplies']['ascent']['failed']=True
            m=LunarEnvironment(c)
            for _ in range(10):m.step(.02,0o777777,state(False))
            self.assertFalse(m.separated);self.assertTrue(m.flight_services.power_available)
            self.assertFalse(m.staging_sequence.deadfaced)

    def test_finite_pressurant_conserved_and_failure_blocks_aps(self):
        for failed in (False,True):
            c=estimate();c['pressurization']['failed']=failed;p=LmFlightServices(c);p.command(0)
            for i in range(1,101):p.advance(i*.02)
            self.assertAlmostEqual(p.helium+p.gas+p.leaked,2)
            self.assertEqual(p.aps_ready,not failed)
            p.advance(2.02,100000);self.assertFalse(p.aps_ready)

    def test_overcurrent_fault_is_transactional_in_vehicle(self):
        c=configuration();c['flight_services']=estimate();c['flight_services']['supplies']['descent']['overcurrent_a']=1
        m=LunarEnvironment(c);before=copy.deepcopy(m.snapshot())
        with self.assertRaisesRegex(ValueError,'power unavailable'):m.step(.02,0o777777,state(False))
        self.assertEqual(m.snapshot(),before)

    def test_pressurization_physically_gates_retained_aps_thrust_and_fuel(self):
        from test_ascent_engine import engine_config
        for failed in (False,True):
            c=configuration();c['flight_services']=estimate();c['flight_services']['pressurization']['failed']=failed
            c['ascent_engine']=engine_config();c['armed']=True;m=LunarEnvironment(c)
            for _ in range(10):m.step(.02,0o777777,state(False))
            self.assertTrue(m.separated);before=m.fuel
            for _ in range(4):m.step(.02,0o777777,state(True))
            self.assertEqual(m.ascent_engine.force>0,not failed)
            self.assertEqual(m.fuel<before,not failed)
            self.assertEqual(m.stage.fuel,c['attached_stage']['fuel_kg'])

    def test_internal_pressure_loss_stops_running_aps_without_refill_or_restage(self):
        from test_ascent_engine import engine_config
        c=configuration();c['flight_services']=estimate();c['ascent_engine']=engine_config();c['armed']=True;m=LunarEnvironment(c)
        for _ in range(10):m.step(.02,0o777777,state(False))
        for _ in range(10):m.step(.02,0o777777,state(True))
        self.assertGreater(m.ascent_engine.force,0);burned=m.ascent_engine.burned
        m.flight_services.config['pressurization']['leak_kg_s']=100.
        for _ in range(10):m.step(.02,0o777777,state(True))
        self.assertEqual(m.ascent_engine.force,0);self.assertFalse(m.flight_services.aps_ready)
        fuel=m.fuel
        for _ in range(10):m.step(.02,0o777777,state(True))
        self.assertEqual(m.fuel,fuel);self.assertGreaterEqual(m.ascent_engine.burned,burned)
        self.assertEqual(len(m.stage_events),1);self.assertTrue(m.flight_services.power_available)
        service=m.flight_services
        self.assertAlmostEqual(service.helium+service.gas+service.leaked,2.)
        self.assertGreater(service.leaked,0)

    def test_no_early_or_unpowered_deadface(self):
        p=LmFlightServices(estimate());p.command(0)
        with self.assertRaises(ValueError):p.disconnect_descent(0)
        p.advance(.02);p.disconnect_descent(.02);self.assertTrue(p.detached)
        p.supplies['descent']['failed']=True;self.assertTrue(p.power_available)

if __name__=='__main__':unittest.main()


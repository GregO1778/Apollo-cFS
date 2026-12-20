import unittest
from sii_hydraulics import SiiHydraulics,estimate
class HydraulicTests(unittest.TestCase):
    def test_locked_reserve_needs_unlock_when_pump_failed(self):
        c=estimate();c['failed_pumps']=[1];r=SiiHydraulics(c);r.advance(.02,[1.]*5)
        self.assertEqual(r.time_fraction(1,.02,.2),0)
        r.command(0o115,.02);r.advance(.04,[1.]*5)
        self.assertGreater(r.time_fraction(1,.02,.2),0)
    def test_work_balance_with_pump_spill_leak_and_actuation(self):
        c=estimate();r=SiiHydraulics(c);r.command(0o115,0)
        for i in range(1,101):r.advance(i*.02,[1.]*5);r.consume(0,.001)
        for i in range(5):self.assertAlmostEqual(r.energy[i],c['capacity_j']*c['initial_fraction']+r.input_j[i]-r.used_j[i]-r.lost_j[i],places=6)
    def test_exhausted_or_unpowered_cannot_move(self):
        c=estimate();c['initial_fraction']=0;c['failed_pumps']=list(range(5));r=SiiHydraulics(c);r.command(0o115,0);r.advance(.02,[1.]*5)
        self.assertEqual(r.time_fraction(0,.02,.2),0)
        with self.assertRaises(ValueError):r.consume(0,.1)
        c=estimate();c['powered']=False;r=SiiHydraulics(c);r.command(0o115,0);r.advance(.02,[1.]*5);self.assertEqual(r.time_fraction(0,.02,.2),0)
    def test_locked_and_unlocked_reserve_drive_real_vehicle_gimbals(self):
        from saturn_flight_fixture import configuration
        from saturn_flight import SaturnFlight
        c=configuration();c['sii_hydraulics']=estimate();c['sii_hydraulics']['failed_pumps']=list(range(5));c['body_rate_rad_s']=[0,.01,0]
        a=SaturnFlight(c);a.advance(.02)
        self.assertTrue(all(e['pitch'].angle==0 for e in a.engines['SII']))
        a.sii_hydraulics.command(0o115,.02);a.advance(.04)
        self.assertTrue(any(e['pitch'].angle!=0 for e in a.engines['SII']))
        self.assertGreater(sum(a.sii_hydraulics.used_j),0)
    def test_bad_drive_is_atomic(self):
        r=SiiHydraulics(estimate());before=r.snapshot()
        with self.assertRaises(ValueError):r.advance(.02,[1.,1.,float('nan'),1.,1.])
        self.assertEqual(r.snapshot(),before)
if __name__=='__main__':unittest.main()

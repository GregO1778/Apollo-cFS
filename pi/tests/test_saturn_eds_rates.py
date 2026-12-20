import math
import unittest
from saturn_eds_rates import EdsRates, estimate

class EdsRateTests(unittest.TestCase):
    def advance(self, model, rates, **kw):
        args=dict(airborne=True, sii_mode=False, crew_enabled=True)
        args.update(kw)
        model.advance(model.seconds+.02, [math.radians(v) for v in rates], **args)

    def test_one_failed_sensor_cannot_abort(self):
        c=estimate();c['sensor_faults']['pitch'][0]='high'
        m=EdsRates(c);self.advance(m,[0,0,0])
        self.assertFalse(m.abort_latched)
        c['sensor_faults']['pitch'][1]='high'
        m=EdsRates(c);self.advance(m,[0,0,0])
        self.assertTrue(m.abort_latched)

    def test_one_failed_low_sensor_preserves_detection(self):
        c=estimate();c['sensor_faults']['roll'][0]='low'
        m=EdsRates(c);self.advance(m,[21,0,0])
        self.assertTrue(m.abort_latched)
        self.assertEqual(m.votes['roll'],[False,True,True])

    def test_two_command_inhibit_and_irrevocable_abort(self):
        m=EdsRates(estimate());m.command(0o137,0)
        self.assertFalse(any(m.inhibited.values()))
        m.command(0o157,0);m.command(0o137,0)
        self.advance(m,[21,5,5]);self.assertFalse(m.abort_latched)
        self.assertTrue(all(m.rate_lights.values()))
        n=EdsRates(estimate());self.advance(n,[21,0,0])
        for cmd in (0o157,0o137,0o21):n.command(cmd,n.seconds)
        self.advance(n,[0,0,0],crew_enabled=False)
        self.assertTrue(n.abort_latched)

    def test_roll_only_and_enable_reset(self):
        m=EdsRates(estimate());m.command(0o117,0);m.command(0o21,0);m.command(0o161,0)
        self.assertFalse(m.inhibited['roll'])
        m.command(0o117,0);m.command(0o161,0)
        self.advance(m,[21,0,0]);self.assertFalse(m.abort_latched)
        self.advance(m,[0,5,0]);self.assertTrue(m.abort_latched)

    def test_power_crew_and_pad_inhibit(self):
        for key in ('powered','crew_enabled','airborne'):
            c=estimate();kw={}
            if key=='powered':c[key]=False
            else:kw[key]=False
            m=EdsRates(c);self.advance(m,[25,10,10],**kw)
            self.assertFalse(m.abort_latched)

    def test_later_stage_threshold_and_platform_indications(self):
        m=EdsRates(estimate());self.advance(m,[0,5,5],sii_mode=True)
        self.assertFalse(m.abort_latched)
        self.advance(m,[0,0,0],platform_failed=True)
        self.assertTrue(all(m.rate_lights.values()))
        m.command(0o157,m.seconds);m.command(0o137,m.seconds)
        self.advance(m,[0,0,0],platform_failed=True)
        self.assertFalse(m.rate_lights['A']);self.assertTrue(m.rate_lights['B'])
        self.advance(m,[0,9.3,0],sii_mode=True)
        self.assertTrue(m.rate_lights['A'])

    def test_integrated_selector_and_physical_rate(self):
        from saturn_flight import SaturnFlight
        from saturn_flight_fixture import configuration
        c=configuration();c['eds_rates']=estimate()
        model=SaturnFlight(c);model.body.rate=[.5,0.,0.]
        model.advance(168/2048000)
        self.assertTrue(model.eds_rates.abort_latched)
        model.consume_selector(dict(sequence=1,cycle=1,stage_mask=0o40000000,address=0o157))
        model.advance(2*168/2048000)
        model.consume_selector(dict(sequence=2,cycle=2,stage_mask=0o40000000,address=0o137))
        self.assertTrue(all(model.snapshot()['eds_rates']['inhibited'].values()))
        self.assertTrue(model.eds_rates.abort_latched)

    def test_invalid_sample_is_atomic(self):
        m=EdsRates(estimate());before=m.snapshot()
        with self.assertRaises(ValueError):self.advance(m,[0,float('nan'),0])
        self.assertEqual(m.snapshot(),before)

if __name__=='__main__':unittest.main()

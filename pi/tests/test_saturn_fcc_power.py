import copy
import unittest
from saturn_fcc_power import FccPower
from saturn_fcc import FlightControlComputer
from saturn_flight import SaturnFlight
from saturn_flight_fixture import configuration


def power(policy='any'):
    return dict(supply=True,trip_policy=policy,failed_open=[],failed_closed=[],provenance='Synthetic relay topology; source IU133/044 identities only')


class FccPowerTests(unittest.TestCase):
    def test_explicit_voting_failure_and_supply(self):
        for policy in ('any','all'):
            p=FccPower(power(policy));self.assertTrue(p.powered)
            p.command(0o133,0);self.assertEqual(p.powered,policy=='all')
            p.command(0o44,.1);self.assertFalse(p.powered)
        c=power();c['failed_open']=['A'];p=FccPower(c)
        p.command(0o133,0);self.assertTrue(p.powered)
        p.command(0o44,0);self.assertFalse(p.powered)
        c=power();c['failed_closed']=['A'];self.assertFalse(FccPower(c).powered)
        c=power();c['supply']=False;self.assertFalse(FccPower(c).powered)

    def test_validation_atomic_and_copy(self):
        p=FccPower(power());before=p.snapshot()
        for t in (-1,True,float('nan'),float('inf')):
            with self.assertRaises(ValueError):p.command(0o133,t)
            self.assertEqual(p.snapshot(),before)
        self.assertFalse(p.command(0o35,0))
        for changes in ({'trip_policy':'unknown'},{'supply':1},{'failed_open':['A','A']},{'failed_open':['A'],'failed_closed':['A']}):
            c=power();c.update(changes)
            with self.assertRaises(ValueError):FccPower(c)
        p.snapshot()['contacts']['A']=True;self.assertTrue(p.powered)

    def test_filter_power_loss_zeroes_output_and_relaxes_state(self):
        c=configuration()['fcc']
        for bank in c['banks'].values():
            for a in bank.values():a['attitude_sections']=[dict(numerator=[0.,0.,4.],denominator=[1.,4.,4.])]
        f=FlightControlComputer(c)
        for _ in range(100):f.step(.01,[0.,.1,0.],[0.,0.,0.])
        before=f.snapshot();self.assertNotEqual(f.output,[0.,0.,0.])
        for _ in range(1000):self.assertEqual(f.step(.01,[0.,100.,0.],[0.,100.,0.],powered=False),[0.,0.,0.])
        after=f.snapshot()
        self.assertLess(abs(after['filter_states'][f.bank]['pitch']['attitude'][0]),abs(before['filter_states'][f.bank]['pitch']['attitude'][0])/1000)
        self.assertAlmostEqual(f.seconds,11,places=10)
        saved=f.snapshot()
        with self.assertRaises(ValueError):f.step(.01,[0.,0.,0.],[0.,0.,0.],powered=1)
        self.assertEqual(f.snapshot(),saved)

    def test_integrated_selector_neutralizes_actual_actuators(self):
        c=configuration();c['fcc_power']=power();p=SaturnFlight(c)
        p.consume(dict(sequence=1,cycle=0,address=0o146,value=20))
        for _ in range(50):p.advance(p.seconds+.01)
        self.assertNotEqual(p.engines['SII'][1]['pitch'].angle,0)
        cycle=6200;p.advance(cycle*168/2048000)
        p.consume_selector(dict(sequence=1,cycle=cycle,stage_mask=0o40000000,address=0o133))
        for _ in range(100):p.advance(p.seconds+.01)
        self.assertFalse(p.fcc_power.powered);self.assertEqual(p.fcc.output,[0.,0.,0.])
        self.assertAlmostEqual(p.engines['SII'][1]['pitch'].angle,0,delta=1e-12)
        self.assertIsNone(p.fault)

    def test_integrated_power_loss_cancels_aps_minimum_pulse(self):
        from test_saturn_aps import configuration as aps_config
        c=aps_config();c['fcc_power']=power();c['initial_ladder_words']=[20,20,20]
        p=SaturnFlight(c);p.propulsion.stages['SIC']['separation_due']=.005;p.propulsion.stages['SII']['separation_due']=.01
        p.advance(.02)
        self.assertTrue(any(j['command'] for m in p.propulsion.ullage.engines for j in m['attitude']))
        cycle=300;p.advance(cycle*168/2048000)
        p.consume_selector(dict(sequence=1,cycle=cycle,stage_mask=0o40000000,address=0o44))
        p.advance(p.seconds+.01)
        self.assertEqual(p.aps.mode,'disabled')
        self.assertFalse(any(j['command'] for m in p.propulsion.ullage.engines for j in m['attitude']))
        # Valve/engine decay remains finite; power loss does not erase impulse.
        burned=p.propulsion.ullage.burned
        p.advance(p.seconds+.01)
        self.assertGreaterEqual(p.propulsion.ullage.burned,burned)
        self.assertAlmostEqual(p.properties['mass'],p.propulsion.mass,places=10)

if __name__=='__main__':unittest.main()

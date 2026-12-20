import copy,math,unittest
from lm_staging import LmStaging
from test_lm_staging import configuration
from tests.test_propulsion_separation import fixture,state
from lunar_environment import LunarEnvironment

def config():
    c=configuration();c['power_response']=dict(threshold=.5,discharge_tau_s=.01,provenance='Engineering RC estimate; retained sequencing, not measured flight circuitry');return c

class PowerResponseTests(unittest.TestCase):
    def test_nominal_delays_match_source_envelope(self):
        s=LmStaging(config());s.command(True,True,False,False)
        self.assertFalse(s.advance(.029));self.assertTrue(s.advance(.03));s.advance(.04)
        self.assertEqual([e['event'] for e in s.events],['structural_release_and_deadface']*2+['K3','K3','cable_cut','cable_cut'])
        for actual,expected in zip([e['seconds'] for e in s.events],[0,0,.015,.020,.030,.040]):self.assertAlmostEqual(actual,expected)
    def test_analytic_decay_and_resume_before_k3(self):
        c=config();c['channels']['B']['powered']=False;s=LmStaging(c);s.command(True,True,False,False)
        s.advance(.01);s.set_power('A',False);self.assertIsNone(s.next_event());self.assertFalse(s.advance(.03))
        q=(1-math.exp(-.01/(.015/math.log(2))))*math.exp(-.02/.01)
        self.assertAlmostEqual(s.channels['A']['charge'][0],q)
        self.assertTrue(s.deadfaced);self.assertTrue(s.channels['A']['structural_release'])
        s.set_power('A',True);due=.03+.015/math.log(2)*math.log((1-q)/.5)
        self.assertAlmostEqual(s.next_event(),due);s.advance(due)
        self.assertTrue(s.channels['A']['k3']);self.assertAlmostEqual(s.next_event(),due+.015)
        self.assertTrue(s.advance(due+.015))
    def test_power_loss_after_k3_preserves_irreversible_actions(self):
        c=config();c['channels']['B']['powered']=False;s=LmStaging(c);s.command(True,True,False,False)
        s.advance(.02);s.set_power('A',False);self.assertFalse(s.advance(.05))
        self.assertTrue(s.channels['A']['k3']);self.assertFalse(s.channels['A']['cut'])
        s.set_power('A',True);self.assertGreater(s.next_event(),.06);self.assertTrue(s.advance(.08))
        self.assertEqual(sum(e['event']=='K3' for e in s.events),1)
    def test_independent_backup_and_loss_of_both_supplies(self):
        s=LmStaging(config());s.command(True,True,False,False);s.advance(.02);s.set_power('A',False)
        self.assertFalse(s.advance(.039));self.assertTrue(s.advance(.04));self.assertFalse(s.channels['A']['cut'])
        t=LmStaging(config());t.command(True,True,False,False);t.advance(.02)
        for name in ('A','B'):t.set_power(name,False)
        self.assertFalse(t.advance(1.));self.assertFalse(any(x['cut'] for x in t.channels.values()))
    def test_arm_removal_disables_charge_without_refiring(self):
        s=LmStaging(config());s.command(True,True,False,False);s.advance(.01)
        s.command(False,False,False,False);self.assertFalse(s.advance(.1))
        s.command(True,False,False,False);self.assertTrue(s.advance(.2))
        self.assertEqual(sum(e['event']=='structural_release_and_deadface' for e in s.events),2)
    def test_partition_invariance_and_same_boundary(self):
        a=LmStaging(config());a.command(True,True,False,False);b=copy.deepcopy(a)
        a.advance(.04)
        for t in (.005,.01,.015,.02,.025,.03,.035,.04):b.advance(t)
        self.assertEqual([e['event'] for e in a.events],[e['event'] for e in b.events])
        for x,y in zip(a.events,b.events):self.assertAlmostEqual(x['seconds'],y['seconds'])
        for n in ('A','B'):
            for x,y in zip(a.channels[n]['charge'],b.channels[n]['charge']):self.assertAlmostEqual(x,y)
    def test_vehicle_backup_and_sensor_impulse(self):
        c=fixture(0);c['staging_sequence']=config();m=LunarEnvironment(c);m.staging_command(True,True,False,False)
        m.step(.02,0o777777,state(False));m.staging_power('A',False);signals=m.step(.02,0o777777,state(False))
        self.assertTrue(m.separated);self.assertAlmostEqual(m.stage_events[0]['seconds'],.04)
        self.assertTrue(any(m.pending_pipa_dv) or any(signals['pipa']));self.assertFalse(m.radar.landing_powered)
    def test_invalid_supply_and_response_are_atomic(self):
        s=LmStaging(config());before=s.snapshot()
        for name,power in [('C',True),('A',1)]:
            with self.assertRaises(ValueError):s.set_power(name,power)
            self.assertEqual(before,s.snapshot())
        for key,val in [('threshold',1.),('threshold',float('nan')),('discharge_tau_s',0),('discharge_tau_s',True)]:
            c=config();c['power_response'][key]=val
            with self.assertRaises(ValueError):LmStaging(c)
    def test_supply_schedule_rejects_invalid_events_before_execution(self):
        from lm_staging import power_schedule
        good=dict(seconds=.02,channel='A',powered=False)
        self.assertEqual(power_schedule([good],.1),{1:[good]})
        for events in ([dict(good,seconds=.01)],[dict(good,seconds=.1)],[dict(good,powered=0)],[good,good],[good,dict(good,seconds=0.)]):
            with self.assertRaises(ValueError):power_schedule(events,.1)
    def test_native_fleet_power_command(self):
        from original_fleet import OriginalFleet
        from tests.test_stage_acquisition import STAGE
        f=OriginalFleet()
        try:
            f.command(dict(command='load'))
            f.command(dict(command='connect_vehicle',configuration=dict(attached_stage=STAGE,staging_sequence=config())))
            f.command(dict(command='staging_contacts',master_arm=True,stage_fire=True,ces_fire=False,abort_stage=False))
            f.command(dict(command='step',seconds=.02))
            f.command(dict(command='staging_power',channel='A',powered=False))
            r=f.command(dict(command='step',seconds=.02))
            self.assertIsNone(r['fault']);self.assertAlmostEqual(r['vehicle']['stage_events'][0]['seconds'],.04)
            self.assertFalse(r['vehicle']['staging_sequence']['supply_power']['A'])
        finally:f.close()

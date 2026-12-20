import unittest
from sii_feed_isolation import SiiFeedIsolation,estimate
from saturn_propulsion import SaturnPropulsion,bench_configuration
from saturn_propulsion_acceptance import advance_to
class FeedTests(unittest.TestCase):
    def test_redundant_valves_close_at_physical_delays(self):
        r=SiiFeedIsolation(estimate());r.command(0o122,0);r.command(0o126,0);r.shutdown([0])
        for i in range(1,15):r.advance(i*.02,[1.]*5,[False]*5)
        self.assertTrue(r.feed_available(0));r.advance(.3,[1.]*5,[False]*5)
        self.assertEqual(r.closed[0],[True,False]);self.assertTrue(r.feed_available(1))
        for i in range(16,23):r.advance(i*.02,[1.]*5,[False]*5)
        self.assertEqual(r.closed[0],[True,True])
    def test_lockout_and_spring_open_power_and_pneumatic_failures(self):
        r=SiiFeedIsolation(estimate());r.command(0o126,0);r.shutdown([0]);self.assertIsNone(r.due[0])
        r.command(0o122,0);r.shutdown([0])
        for i in range(1,26):r.advance(i*.02,[1.]*5,[False]*5)
        self.assertFalse(r.feed_available(0))
        for key in ('powered','pneumatic'):
            r.config[key]=False;self.assertTrue(r.feed_available(0));r.config[key]=True
    def test_start_limiter_only_trips_low_commanded_engine_and_latches(self):
        r=SiiFeedIsolation(estimate());r.command(0o75,0)
        self.assertEqual(r.advance(.02,[0.,1.,0.,1.,1.],[True,True,False,True,True]),[0])
        self.assertEqual(r.advance(.04,[0.]*5,[True,False,False,False,False]),[])
        r.command(0o55,.04);self.assertEqual(r.advance(.06,[0.]*5,[True]*5),[])
    def test_actual_propulsion_cuts_failed_start_only(self):
        c=bench_configuration();c['stages']['SII']['feed_isolation']=estimate()
        p=SaturnPropulsion(c);s=p.stages['SII'];s['commands']=[True]*5;s['starts']=1;s['fractions']=[0.,1.,1.,1.,1.]
        p._command('SII',0o75);advance_to(p,.02)
        self.assertEqual(s['commands'],[False,True,True,True,True]);self.assertGreater(s['burned'],0)
        self.assertEqual(s['shutdowns'][-1]['reason'],'start_limiter')
    def test_failed_closed_valve_removes_real_thrust(self):
        c=bench_configuration();q=estimate();q['failed_closed']=[2];c['stages']['SII']['feed_isolation']=q
        p=SaturnPropulsion(c);s=p.stages['SII'];s['commands']=[True]*5;s['starts']=1
        advance_to(p,1);self.assertEqual(s['fractions'][2],0);self.assertGreater(s['fractions'][1],.9)
    def test_integrated_snapshot_is_serializable_and_contains_feed_state(self):
        import json
        c=bench_configuration();c['stages']['SII']['feed_isolation']=estimate()
        p=SaturnPropulsion(c);result=json.loads(json.dumps(p.snapshot()))
        self.assertEqual(result['feed_isolation']['SII']['feed_available'],[True]*5)
        self.assertNotIn('feed_isolation',result['stages']['SII'])
    def test_only_physical_feed_functions_are_reported_owned(self):
        c=bench_configuration();c['stages']['SII']['feed_isolation']=estimate();p=SaturnPropulsion(c)
        for i,a in enumerate((0o75,0o55,0o122,0o126,0o54,0o134),1):
            advance_to(p,i*168/2048000)
            p.consume(dict(sequence=i,cycle=i,stage_mask=0o4000000,address=a))
        self.assertEqual(set(p.unmodeled),{'SII/054','SII/134'})
    def test_invalid_feedback_is_transactional(self):
        r=SiiFeedIsolation(estimate());before=r.snapshot()
        with self.assertRaises(ValueError):r.advance(.02,[float('nan')]*5,[True]*5)
        self.assertEqual(r.snapshot(),before)
if __name__=='__main__':unittest.main()

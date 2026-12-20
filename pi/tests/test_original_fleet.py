"""Real-process clock coordination, timed input, isolation and fail-stop tests."""
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from original_fleet import OriginalFleet

class SynchronizedOriginals(unittest.TestCase):
    def setUp(self):self.fleet=OriginalFleet();self.fleet.command({'command':'load'})
    def tearDown(self):self.fleet.close()
    def step(self,t):return self.fleet.command({'command':'step','seconds':t})
    def schedule(self,t,program='Luminary210',**c):return self.fleet.command({'command':'schedule','at':t,'program':program,'input':c})
    def test_four_distinct_workers_share_fractional_clock(self):
        self.assertEqual(len({s.process.pid for s in self.fleet.sessions.values()}),4)
        for _ in range(10):state=self.step(.1)
        self.assertEqual(state['seconds'],1)
        self.assertEqual(state['computers']['Luminary210']['cycles'],85334)
        for computer in state['computers'].values():self.assertTrue(0<=computer['seconds']-1<.001)
        self.assertIsNone(state['fault'])
    def test_inputs_apply_at_boundary_in_order_only_to_target(self):
        self.step(2)
        for count in (7,-2):self.schedule(2.05,command='sensor',sensor='pipa',axis='x',counts=count)
        s=self.step(.04)
        self.assertEqual(len(s['pending']),2)
        self.assertEqual(s['computers']['Luminary210']['sensors']['pipa'][0],0)
        s=self.step(.01)
        self.assertEqual(s['pending'],[])
        self.assertEqual([e['id'] for e in s['events']],[1,2])
        self.assertEqual(s['computers']['Luminary210']['sensors']['pipa'][0],5)
        self.assertEqual(s['computers']['Artemis072']['sensors']['pipa'][0],0)
        self.assertTrue(all(0<=e['actual_computer_seconds']-2.05<.001 for e in s['events']))
    def test_invalid_input_and_time_do_not_change_any_computer(self):
        self.step(.1);before=self.fleet.command({'command':'state'})
        for c in [{'command':'step','seconds':float('nan')},{'command':'step','seconds':-1},
                  {'command':'schedule','at':0,'program':'FP8','input':{'command':'input','channel':0,'value':0}},
                  {'command':'schedule','at':1,'program':'FP8','input':{'command':'input','channel':17,'value':0}},
                  {'command':'schedule','at':1,'program':'Luminary210','input':{'command':'key','key':'ENTER'}}]:
            with self.assertRaises(ValueError):self.fleet.command(c)
            self.assertEqual(self.fleet.command({'command':'state'}),before)
    def test_worker_failure_stops_group_and_restart_recovers(self):
        process=self.fleet.sessions['FP8'].process;process.terminate();process.join(timeout=2)
        with self.assertRaises(ValueError):self.step(1)
        faulted=self.fleet.command({'command':'state'})
        self.assertIsNotNone(faulted['fault'])
        self.assertEqual(faulted['seconds'],0)
        with self.assertRaises(ValueError):self.step(1)
        self.assertEqual(self.fleet.command({'command':'state'}),faulted)
        self.fleet.command({'command':'load'})
        self.assertIsNone(self.step(.1)['fault'])
    def test_cancel_and_repeated_run_are_deterministic(self):
        def run():
            self.schedule(.25,command='sensor',sensor='pipa',axis='y',counts=9)
            return self.step(.5)
        first=run();self.fleet.command({'command':'load'});second=run()
        self.assertEqual(first,second)
        s=self.schedule(1,command='sensor',sensor='pipa',axis='x',counts=11)
        identifier=s['pending'][0]['id']
        self.fleet.command({'command':'cancel','id':identifier})
        self.assertEqual(self.step(.5)['applied_events'],1)
    def test_input_failure_stops_at_boundary_without_advancing_further(self):
        for count in (20,-20):self.schedule(.2,command='sensor',sensor='cdu',axis='x',counts=count)
        with self.assertRaises(ValueError):self.step(1)
        s=self.fleet.command({'command':'state'})
        self.assertEqual(s['seconds'],.2)
        self.assertEqual(s['applied_events'],1)
        self.assertEqual(len(s['pending']),1)
        self.assertIn('Input 2 failed',s['fault'])
    def test_clock_gate_rejects_a_worker_that_does_not_reach_boundary(self):
        stale=self.fleet.states['Artemis072']
        with patch.object(self.fleet.sessions['Artemis072'],'command',return_value=stale):
            with self.assertRaises(ValueError):self.step(.1)
        state=self.fleet.command({'command':'state'})
        self.assertEqual(state['seconds'],0)
        self.assertIn('clock outside requested boundary',state['fault'])

if __name__=='__main__':unittest.main()

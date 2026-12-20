import math,tempfile,unittest
from pathlib import Path
from flight import Flight,LIB
from server import Mission

def complete(scenario, fault=None):
    f=Flight();f.command('mission',scenario)
    if fault:f.command('demo_fault',*fault)
    for _ in range(41):
        f.tick(6000);s=f.snapshot()
        if s['demo']['done']:return s
    raise AssertionError('Scenario did not stop')

class MissionDemonstrations(unittest.TestCase):
    def test_all_nominal_targets_are_reached(self):
        for scenario in range(1,8):
            with self.subTest(scenario=scenario):
                s=complete(scenario);d=s['demo'];self.assertFalse(d['failed']);self.assertGreater(s['time'],1)
                self.assertGreaterEqual(s['fuel'],0)
                if scenario<=3:self.assertGreater(d['pericenter'],10000 if scenario==3 else 140000)
                if scenario==4:self.assertLessEqual(d['contact_speed'],.15)
                if scenario==5:self.assertGreaterEqual(d['energy'],200000)
                if scenario>=6:self.assertEqual(d['chute'],2);self.assertLessEqual(d['contact_speed'],12)
    def test_total_mass_accounting_through_all_stages(self):
        f=Flight();f.command('mission',1);initial=f.snapshot()['mass'];stages=set()
        for _ in range(1000):
            f.tick(100);s=f.snapshot();d=s['demo'];stages.add(d['stage'])
            self.assertAlmostEqual(initial,s['mass']+d['burned']+d['jettisoned'],delta=.002)
            if d['done']:break
        self.assertEqual(stages,{0,1,2});self.assertEqual(d['jettisoned'],167000)
    def test_lunar_release_conserves_mass_without_position_jump(self):
        f=Flight();f.command('mission',3);before=f.snapshot();f.tick();after=f.snapshot()
        self.assertEqual(after['demo']['jettisoned'],4900)
        self.assertAlmostEqual(before['mass'],after['mass']+after['demo']['burned']+4900,delta=.002)
        self.assertLess(math.dist(before['demo']['position'],after['demo']['position']),.01)
    def test_no_thrust_launch_impacts_instead_of_playing_success(self):
        s=complete(1,(0,0));self.assertTrue(s['demo']['failed']);self.assertEqual(s['demo']['burned'],0);self.assertLess(s['time'],2)
    def test_no_parachute_changes_entry_outcome(self):
        s=complete(6,(3,1));self.assertTrue(s['demo']['failed']);self.assertEqual(s['demo']['chute'],0);self.assertGreater(s['demo']['contact_speed'],50)
    def test_docking_guidance_failure_misses_capture(self):
        s=complete(4,(1,0));self.assertTrue(s['demo']['failed'])
    def test_coast_conserves_energy_and_angular_momentum(self):
        f=Flight();f.command('mission',5);f.command('demo_fault',2,1);a=f.snapshot()['demo'];f.tick(60000);b=f.snapshot()['demo']
        self.assertAlmostEqual(a['energy'],b['energy'],delta=.01)
        h=lambda d:d['position'][0]*d['velocity'][1]-d['position'][1]*d['velocity'][0]
        self.assertAlmostEqual(h(a),h(b),delta=.01);self.assertEqual(b['burned'],0)
    def test_staging_does_not_teleport_vehicle(self):
        f=Flight();f.command('mission',2);last=f.snapshot()
        for _ in range(1000):
            f.tick();s=f.snapshot()
            if s['demo']['stage']!=last['demo']['stage']:
                self.assertLess(math.dist(s['demo']['position'],last['demo']['position']),30)
                self.assertLess(math.dist(s['demo']['velocity'],last['demo']['velocity']),1)
                return
            last=s
        self.fail('First separation not observed')
    def test_phase_reset_and_descent_restore(self):
        f=Flight();f.command('mission',5);f.tick(100);f.command('reset');self.assertEqual(f.snapshot()['time'],0)
        f.command('descent');s=f.snapshot();self.assertEqual(s['demo']['scenario'],0);self.assertEqual(s['position'][2],2400)
    def test_invalid_commands_leave_state_unchanged(self):
        f=Flight();f.command('mission',3)
        for name,a,b in [('mission',0,0),('mission',1.2,0),('demo_fault',0,-1),('demo_fault',0,2),('demo_fault',1,.5),('demo_fault',4,1),('abort',0,0)]:
            before=f.snapshot()
            with self.assertRaises(ValueError):f.command(name,a,b)
            self.assertEqual(before,f.snapshot())
    def test_checkpoint_restores_phase_and_deterministic_continuation(self):
        f=Flight();f.command('mission',4);f.tick(1000)
        with tempfile.TemporaryDirectory() as folder:
            p=Path(folder)/'state';f.checkpoint(p);f.tick(1000);expected=f.snapshot();f.restore(p);f.tick(1000);self.assertEqual(f.snapshot(),expected)
        self.assertEqual(LIB.apollo_valid(f.memory),1)
    def test_backend_paused_step_and_history(self):
        with tempfile.TemporaryDirectory() as folder:
            m=Mission(data_dir=folder,udp_port=0,telemetry_port=0)
            try:
                m.command({'command':'mission','a':4});s=m.command({'command':'demo_step','a':1})
                self.assertFalse(s['running']);self.assertEqual(s['time'],1);self.assertGreater(s['history'][-1][4],0)
                m.command({'command':'start'})
                with self.assertRaises(ValueError):m.command({'command':'demo_step','a':1})
            finally:m.log.close();m.tlm.close();m.original.close();m.fleet.close()
    def test_confirmed_cfs_phase_change_clears_previous_trajectory(self):
        with tempfile.TemporaryDirectory() as folder:
            m=Mission(data_dir=folder,udp_port=0,telemetry_port=0)
            try:
                m.external=True;m.flight.command('mission',1);m.record();m.flight.tick(100);m.record()
                self.assertEqual(len(m.history),2)
                m.flight.command('mission',4);m.record()
                self.assertEqual(len(m.history),1);self.assertEqual(m.history[0][0],0)
                self.assertEqual(len(m.events),1)
            finally:m.log.close();m.tlm.close();m.original.close();m.fleet.close()

if __name__=='__main__':unittest.main()

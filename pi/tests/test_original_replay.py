"""Original-engine sensor routing and checkpoint continuation checks."""
import json
from pathlib import Path
import sys
import tempfile
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from original_runtime import OriginalSession

class ReplayAndSensors(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        self.path=Path(self.temp.name)/'checkpoint.json'
        self.session=OriginalSession(self.path)
    def tearDown(self):
        self.session.close();self.temp.cleanup()
    def command(self,**c):return self.session.command(c)
    def test_retained_reset_blocks_unsupported_replay_checkpoint(self):
        self.command(command='load',program='Luminary210')
        self.command(command='step',seconds=2)
        self.command(command='retained_reset')
        with self.assertRaisesRegex(ValueError,'cannot be replayed'):self.command(command='save_checkpoint')
        self.assertFalse(self.path.exists())
    def test_pipa_pulses_reach_real_counter_without_advancing_clock(self):
        self.command(command='load',program='Luminary210')
        self.command(command='sensor',sensor='pipa',axis='x',counts=100)
        s=self.command(command='sensor',sensor='pipa',axis='x',counts=-40)
        self.assertEqual(s['sensors']['pipa'],[60,0,0])
        self.assertEqual(s['cycles'],0)
        self.assertEqual(self.command(command='memory',bank=0,address=0o37)['value'],60)
        self.command(command='sensor',sensor='pipa',axis='z',counts=-1)
        self.assertEqual(self.command(command='memory',bank=0,address=0o41)['value'],0o77776)
        with self.assertRaises(ValueError):self.command(command='sensor',sensor='pipa',axis='x',counts=1001)
        self.assertEqual(self.command(command='memory',bank=0,address=0o37)['value'],60)
    def test_cdu_pulses_are_rate_limited_and_reach_the_counter(self):
        self.command(command='load',program='Luminary210')
        self.command(command='step',seconds=2)
        s=self.command(command='sensor',sensor='cdu',axis='x',counts=10)
        self.assertEqual(s['sensors']['cdu'][0],0)
        with self.assertRaises(ValueError):self.command(command='sensor',sensor='cdu',axis='x',counts=-1)
        s=self.command(command='step',seconds=.1)
        self.assertEqual(s['sensors']['cdu'][0],10)
        self.command(command='sensor',sensor='cdu',axis='x',counts=-3)
        s=self.command(command='step',seconds=.1)
        self.assertEqual(s['sensors']['cdu'][0],7)
        # The rejected overlapping batch changed nothing and must not invalidate a save.
        self.assertEqual(self.command(command='save_checkpoint')['checkpoint'],'Saved replay checkpoint')
    def test_fast_cdu_rate_signed_delivery_and_replay(self):
        self.command(command='load',program='Luminary210')
        self.command(command='step',seconds=2)
        for sensor in ('pipa',):
            with self.assertRaises(ValueError):
                self.command(command='sensor',sensor=sensor,axis='x',counts=1,rate='fast')
        self.command(command='sensor',sensor='cdu',axis='x',counts=64,rate='fast')
        with self.assertRaises(ValueError):
            self.command(command='sensor',sensor='cdu',axis='x',counts=-1,rate='fast')
        state=self.command(command='step',seconds=.03)
        self.assertEqual(state['sensors']['cdu'][0],64)
        self.command(command='sensor',sensor='cdu',axis='x',counts=-65,rate='fast')
        state=self.command(command='step',seconds=.03)
        self.assertEqual(state['sensors']['cdu'][0],32767)
        before=self.command(command='fingerprint')
        self.command(command='save_checkpoint')
        self.command(command='restore_checkpoint')
        self.assertEqual(self.command(command='fingerprint'),before)

    def test_replay_and_future_execution_match_for_all_original_engines(self):
        for program in ('Luminary210','Artemis072','FP8','AS512'):
            with self.subTest(program=program):
                self.command(command='load',program=program)
                self.command(command='step',seconds=2)
                if program in ('Luminary210','Artemis072'):
                    self.command(command='sensor',sensor='cdu',axis='y',counts=23)
                    self.command(command='sensor',sensor='pipa',axis='z',counts=17)
                    self.command(command='key',key='VERB')
                elif program=='FP8':self.command(command='deda',address='410',value='+10000')
                saved=self.command(command='fingerprint')
                self.command(command='save_checkpoint')
                self.command(command='step',seconds=3)
                future=self.command(command='fingerprint')
                self.command(command='restore_checkpoint')
                self.assertEqual(self.command(command='fingerprint'),saved)
                self.command(command='step',seconds=3)
                self.assertEqual(self.command(command='fingerprint'),future)
    def test_corrupt_or_incompatible_checkpoint_retains_current_computer(self):
        self.command(command='load',program='FP8')
        self.command(command='save_checkpoint')
        original=json.loads(self.path.read_text())
        before=self.command(command='fingerprint')
        for key,value in [('identity',{}),('fingerprint','wrong'),('journal',[{'command':'close'}])]:
            broken={**original,key:value};self.path.write_text(json.dumps(broken))
            with self.assertRaises(ValueError):self.command(command='restore_checkpoint')
            self.assertEqual(self.command(command='fingerprint'),before)
    def test_checkpoint_survives_new_session(self):
        self.command(command='load',program='Artemis072')
        self.command(command='step',seconds=.123)
        expected=self.command(command='fingerprint')
        self.command(command='save_checkpoint');self.session.close()
        self.session=OriginalSession(self.path)
        self.command(command='restore_checkpoint')
        self.assertEqual(self.command(command='fingerprint'),expected)

if __name__=='__main__':unittest.main()

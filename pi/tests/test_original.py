"""Evidence from original binaries, actual console routines, and isolation boundaries."""
import hashlib
import json
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from original_runtime import OriginalSession,ROOT
from original.lvdc_image import read_tsv
from original.telemetry import decode,signed_word,definitions

class OriginalPrograms(unittest.TestCase):
    def test_pro_key_preserves_other_channel_032_contacts(self):
        from original_runtime import Computer
        c=Computer('Luminary210')
        initial=0o77777 & ~(1<<2) & ~(1<<7)
        c.lib.cpu_input(0o32,initial)
        c.command(dict(command='key',key='PRO'))
        self.assertEqual(c.lib.cpu_input_read(0o32),initial)

    def setUp(self):self.session=OriginalSession()
    def tearDown(self):self.session.close()
    def load(self,name):
        self.session.command({'command':'load','program':name})
        return self.session.command({'command':'step','seconds':2})
    def test_assembled_binaries_match_archives(self):
        validation=json.loads((ROOT/'assembly-validation.json').read_text())
        for name,v in validation.items():
            with self.subTest(program=name):
                d=ROOT/'programs'/name
                data=(d/(name+'.bin')).read_bytes()
                self.assertEqual(hashlib.sha256(data).hexdigest(),v['sha256'])
                self.assertEqual(data,(d/('binLEMAP.bin' if name=='FP8' else 'oct2bin.bin')).read_bytes())
    def test_lvdc_preserves_every_archived_word(self):
        d=ROOT/'programs/AS512';ref=read_tsv(d/'LVDC-AS512.tsv');runtime=read_tsv(d/'AS512-runtime.tsv')
        self.assertEqual(len(ref),43500)
        self.assertTrue(all(runtime.get(k)==v for k,v in ref.items()))
        self.assertEqual(len(runtime)-len(ref),524)
    def test_both_agcs_execute_original_v35(self):
        for name in ('Luminary210','Artemis072'):
            with self.subTest(program=name):
                self.load(name)
                for key in ('RSET','VERB','3','5','ENTER'):self.session.command({'command':'key','key':key})
                s=self.session.command({'command':'step','seconds':1})
                self.assertEqual(s['dsky'],{'program':'88','verb':'88','noun':'88','registers':['+88888']*3})
                self.assertGreater(s['output_writes'],100)
    def test_original_ags_deda_changes_real_guidance_selector(self):
        self.load('FP8')
        s=self.session.command({'command':'deda','address':'410'})
        self.assertEqual((s['deda_address'],s['deda_value']),('410','+00000'))
        self.session.command({'command':'deda','address':'410','value':'+10000'})
        s=self.session.command({'command':'memory','address':0o410})
        # FP8's S10=1B3: 2**(17-3), written by FP8's DEDA input routine.
        self.assertEqual(s['value'],2**14)
        s=self.session.command({'command':'deda','address':'410'})
        self.assertEqual((s['deda_address'],s['deda_value']),('410','+10000'))
    def test_lvdc_executes_62_seconds_without_memory_fault(self):
        self.load('AS512')
        for _ in range(6):s=self.session.command({'command':'step','seconds':10})
        self.assertEqual(s['failure'],0)
        self.assertGreater(s['instructions'],600000)
        self.assertGreater(s['output_writes'],10000)
        rows={r['name']:r for r in s['telemetry']}
        self.assertGreater(rows['D.VTAS']['values'][0]['value'],60)
        self.assertLessEqual(rows['D.VTAS']['values'][0]['value'],s['seconds'])
        self.assertGreater(rows['D.VVS']['values'][0]['value'],0)
        self.assertEqual(rows['D.VXS']['scales'],[23,27])
        # Interrupt-driven scheduling changes telemetry cadence; verify ongoing
        # fresh samples rather than the former free-running-loop sample count.
        self.assertGreater(rows['D.VTAS']['samples'], 0)
        previous_samples = rows['D.VTAS']['samples']
        s = self.session.command({'command':'step','seconds':2})
        current = {r['name']:r for r in s['telemetry']}
        self.assertGreater(current['D.VTAS']['samples'], previous_samples)
        # Reading state must not advance or count the same sample again.
        self.assertEqual(s['telemetry'],self.session.command({'command':'state'})['telemetry'])
        s=self.session.command({'command':'load','program':'AS512'})
        self.assertEqual(s['telemetry'],[])
    def test_telemetry_signed_scales_and_aliases(self):
        self.assertEqual(signed_word(0o377777776),-2)
        self.assertEqual(signed_word(0o377777777),-1)
        self.assertEqual(signed_word(0o200000000),-(2**25))
        self.assertEqual(signed_word(0),0)
        self.assertEqual(signed_word(0o177777777),2**25-1)
        rows=decode([[0o0000,1024,2048000,1],[0o0001,2**24,1,1],[0o0034,0o377777773,2,1],[0o0004,10,3,1]])
        byname={r['name']:r for r in rows}
        self.assertEqual(byname['D.VTAS']['values'][0]['value'],1)
        self.assertEqual(byname['D.VGCZ']['values'][0]['value'],.5)
        self.assertEqual([v['value'] for v in byname['D.VZS']['values']],[-1.25,-20])
        self.assertIn('V.OACZ',byname)
        self.assertEqual(byname['D.VACZ']['values'],[])
    def test_telemetry_mode_and_sector_dump_boundaries(self):
        self.assertIn(0o2530,definitions())
        rows=decode([[0o2530,2**24,1,1],[0o4470,1,2,1],[0o4474,2,3,1],[0o7777,3,4,1]])
        self.assertEqual(len(rows),1)
        self.assertEqual(rows[0]['name'],'V.K3')
        self.assertEqual(rows[0]['values'][0]['value'],1)
    def test_restart_has_no_previous_computer_state(self):
        self.load('Luminary210')
        self.session.command({'command':'key','key':'VERB'})
        s=self.session.command({'command':'load','program':'Luminary210'})
        self.assertEqual(s['cycles'],0)
        self.assertEqual(s['output_writes'],0)
        self.assertEqual(s['relays'],[0]*16)
    def test_bad_requests_do_not_advance_computer(self):
        self.load('Luminary210')
        before=self.session.command({'command':'state'})['cycles']
        for request in ({'command':'step','seconds':100},{'command':'step','seconds':float('nan')},{'command':'input','channel':-1,'value':0},{'command':'key','key':'BAD'},{'command':'memory','bank':100,'address':0}):
            with self.assertRaises(ValueError):self.session.command(request)
        self.assertEqual(self.session.command({'command':'state'})['cycles'],before)
    def test_fractional_steps_preserve_agc_clock(self):
        self.session.command({'command':'load','program':'Luminary210'})
        for _ in range(10):s=self.session.command({'command':'step','seconds':.1})
        self.assertEqual(s['cycles'],85333)

if __name__=='__main__':unittest.main()

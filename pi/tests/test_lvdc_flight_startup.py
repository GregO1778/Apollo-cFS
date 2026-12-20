import tempfile
import unittest
from pathlib import Path
from lvdc_flight_startup import write_flight_profile
from original.lvdc_image import read_tsv, write_tsv
from original_runtime import Computer
from saturn_sequence_acceptance import write_profile, FOLDER, STAGE_MASK


class FlightStartup(unittest.TestCase):
    def setUp(self):
        root=Path(__file__).resolve().parents[1]/'validation'
        self.temp=tempfile.TemporaryDirectory(prefix='flight-startup-test-',dir=root)
        self.addCleanup(self.temp.cleanup)
        self.path=Path(self.temp.name)/'profile.tsv'

    def test_original_words_preserved_and_existing_file_protected(self):
        info=write_flight_profile(self.path,20000.)
        archive=read_tsv(FOLDER/'LVDC-AS512.tsv');image=read_tsv(self.path)
        self.assertTrue(all(image.get(k)==v for k,v in archive.items()))
        self.assertEqual(info['preserved_archived_words'],43500)
        before=self.path.read_bytes()
        with self.assertRaises(ValueError):write_flight_profile(self.path,21000.)
        self.assertEqual(self.path.read_bytes(),before)

    def test_invalid_ground_time_rejected_without_creating_profile(self):
        for value in (True, float('nan'),float('inf'),0.,10304.,24000.):
            with self.assertRaises(ValueError):write_flight_profile(self.path,value)
            self.assertFalse(self.path.exists())

    def test_invalid_roll_rejected_without_creating_profile(self):
        for value in (True,float('nan'),float('inf'),-90.01,90.,'12'):
            with self.assertRaises(ValueError):write_flight_profile(self.path,19963.04,value)
            self.assertFalse(self.path.exists())

    def test_original_reconstructs_saved_preflight_roll(self):
        from lvda_resolvers import ideal_inputs
        for index,angle in enumerate((-90.,-12.,-5.625,-0.001,0.,2.8125,5.625,12.,89.999,-1.504)):
            with self.subTest(angle=angle):
                path=self.path.with_name(f'roll-{index}.tsv')
                info=write_flight_profile(path,19963.04,angle)
                archive=read_tsv(FOLDER/'LVDC-AS512.tsv');image=read_tsv(path)
                self.assertTrue(all(image.get(k)==v for k,v in archive.items()))
                c=Computer('AS512')
                self.assertEqual(c.lib.cpu_load(str(path.with_suffix('')).encode()),0)
                c.command(dict(command='selector_enable',powered_stage_mask=STAGE_MASK))
                for item in ideal_inputs([angle,0.,0.]):
                    self.assertEqual(c.lib.cpu_input(item['port'],item['value']),0)
                c.advance(1.);c.advance(1.)
                self.assertEqual(c.status()['failure'],0)
                bank=0*48+0o16*3+2
                self.assertEqual(c.lib.cpu_memory(bank,0o376),info['preflight_roll']['fine_word'])
                self.assertEqual(c.lib.cpu_memory(bank,0o377),info['preflight_roll']['backup_word'])
                word=c.lib.cpu_memory(2*48+0o17*3+2,0o135)
                signed=word-(1<<26) if word&(1<<25) else word
                self.assertAlmostEqual(signed/(1<<25)*180.,angle,delta=5.625/2016)

    def test_original_rejects_normal_mode_without_preflight(self):
        info=write_profile(self.path);memory=read_tsv(self.path)
        address=int(info['literal_offset_octal'],8)
        for module in (2,3):
            memory[module,0o17,2,address]=memory[2,0o17,2,0o216]|memory[2,0o17,2,0o236]
        write_tsv(self.path,memory)
        c=Computer('AS512');self.assertEqual(c.lib.cpu_load(str(self.path.with_suffix('')).encode()),0)
        c.command(dict(command='selector_enable',powered_stage_mask=STAGE_MASK));c.advance(1)
        bank=2*48+0o17*3+2
        self.assertEqual(c.lib.cpu_memory(bank,0o271),0o330000000>>1)
        state=c.status();pc=state['pc']
        self.assertEqual((((pc>>25)&1)|((pc<<1)&6),(pc>>2)&15,(pc>>6)&1,(pc>>7)&255),(6,0o15,1,0o346))
        self.assertEqual(state['failure'],0)  # intentional original halt, not CPU failure

    def test_ground_azimuth_handoff_survives_flight_initialization(self):
        # Independent evaluation of GFP P.H10..14, P.TLO and P.TSD1.
        # Check multiple epochs so a hard-coded Apollo 17 azimuth cannot pass.
        from original.telemetry import signed_word
        for index,gmt in enumerate((10304.57,15000.,19963.04,23000.)):
            with self.subTest(gmt=gmt):
                path=self.path.with_name(f'azimuth-{index}.tsv')
                info=write_flight_profile(path,gmt)
                c=Computer('AS512')
                self.assertEqual(c.lib.cpu_load(str(path.with_suffix('')).encode()),0)
                c.command(dict(command='selector_enable',powered_stage_mask=STAGE_MASK))
                c.advance(2.)
                self.assertEqual(c.status()['failure'],0)
                flight=c.lib.cpu_memory(2*48+0o16*3+2,0o142)
                # Later initialization reuses/resets the ground workspace;
                # the retained flight azimuth is the operative result.
                u=(info['encoded_preflight_gmt_seconds']-10304.57)/13131.74
                expected=sum(a*u**n for n,a in enumerate((.4001007,.1547161,-.03298912,.02341133,.01022298)))
                self.assertAlmostEqual(signed_word(flight)/2**25,expected,delta=2e-6)


if __name__=='__main__':unittest.main()

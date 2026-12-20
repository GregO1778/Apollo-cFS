import math
import unittest
from cm_saturn_dac import CmSaturnDac,estimate
class DacTests(unittest.TestCase):
    def send(self,d,address,value):d.consume(dict(sequence=d.sequence+1,cycle=d.cycle+1,address=address,value=value))
    def output(self,d,**kw):
        c=dict(iu_enabled=True,crew_cmc=True,coast=True,guidance_failed=False,connected=True);c.update(kw);return d.output(**c)
    def test_original_probe_bursts_and_neutral_cancellation(self):
        d=CmSaturnDac(estimate());self.send(d,0o12,0o440)
        for v in (0o40030,0o40030,0o40020):self.send(d,0o175,v)
        self.assertAlmostEqual(self.output(d)['values'][1],math.radians(.5))
        for v in (0o30,0o30,0o20):self.send(d,0o175,v)
        self.assertEqual(self.output(d)['values'],[0.,0.,0.])
    def test_takeover_interlocks(self):
        d=CmSaturnDac(estimate());self.send(d,0o12,0o440);self.send(d,0o174,0o20)
        for key in ('iu_enabled','crew_cmc','connected'):self.assertFalse(self.output(d,**{key:False})['active'])
        self.assertFalse(self.output(d,coast=False)['active'])
        self.assertTrue(self.output(d,coast=False,guidance_failed=True)['active'])
    def test_coarse_alignment_is_not_a_saturn_command(self):
        d=CmSaturnDac(estimate());self.send(d,0o12,0o450);self.send(d,0o174,20)
        self.assertEqual(d.counts,[0,0,0]);self.assertFalse(self.output(d)['active'])
    def test_disable_and_power_loss_clear_dacs(self):
        d=CmSaturnDac(estimate());self.send(d,0o12,0o440);self.send(d,0o174,20);self.send(d,0o12,0o400)
        self.assertEqual(d.counts,[0,0,0])
        self.send(d,0o12,0o440);self.send(d,0o174,20);d.set_power(False)
        self.assertEqual(d.counts,[0,0,0]);self.assertFalse(self.output(d)['active'])
    def test_lost_frame_and_overflow_latch_without_committing(self):
        for bad in (dict(sequence=3,cycle=2,address=0o174,value=1),dict(sequence=2,cycle=2,address=0o174,value=193)):
            d=CmSaturnDac(estimate());self.send(d,0o12,0o440)
            with self.assertRaises(ValueError):d.consume(bad)
            self.assertEqual(d.sequence,1);self.assertEqual(d.counts,[0,0,0]);self.assertTrue(d.fault)
            with self.assertRaises(ValueError):self.output(d)
    def test_unrelated_frames_preserve_stream_continuity(self):
        d=CmSaturnDac(estimate());self.send(d,0o10,0);self.send(d,0o12,0o440)
        self.assertEqual(d.sequence,2)
if __name__=='__main__':unittest.main()

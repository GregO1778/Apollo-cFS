import unittest
from isolated_agc import IsolatedAgc

class IsolationTests(unittest.TestCase):
    def test_loading_lm_does_not_reset_cm_or_share_capture(self):
        cm=IsolatedAgc('Artemis072')
        try:
            cm.command(dict(command='wire_enable'));cm.advance(.02,ceil_boundary=True)
            before=cm.command(dict(command='state'))['cycles']
            lm=IsolatedAgc('Luminary210')
            try:
                lm.command(dict(command='wire_enable'))
                self.assertEqual(lm.cpu_cycles(),0)
                self.assertEqual(cm.command(dict(command='state'))['cycles'],before)
                lm.advance(.04,ceil_boundary=True)
                self.assertGreater(lm.cpu_cycles(),before)
                self.assertEqual(cm.command(dict(command='state'))['cycles'],before)
                self.assertNotEqual(cm.process.pid,lm.process.pid)
            finally:lm.close()
        finally:cm.close()

    def test_original_fp8_accepts_physical_feedback_in_private_worker(self):
        ags=IsolatedAgc('FP8')
        try:
            ags.advance(.02,ceil_boundary=True)
            before=ags.cpu_cycles()
            self.assertEqual(ags.cpu_port_packet(0o14,3),0)
            self.assertEqual(ags.cpu_port_packet(0o13,7),0)
            self.assertEqual(ags.cpu_input(4,0o4000),0)
            self.assertEqual(ags.status()['input_ports'][4],0o4000)
            ags.advance(.02,ceil_boundary=True)
            self.assertGreater(ags.cpu_cycles(),before)
            self.assertEqual(len(ags.status()['ports']),17)
        finally:ags.close()

    def test_exact_forward_clock_executes_and_drains_without_reset(self):
        from fractions import Fraction
        a=IsolatedAgc('Artemis072');b=IsolatedAgc('Artemis072')
        try:
            for c in (a,b):c.command(dict(command='wire_enable'))
            a.advance(.12,ceil_boundary=True);frames=a.command(dict(command='wire_drain'))['frames']
            captured=b.advance_to_clock(b.hz*Fraction(3,25))
            self.assertEqual(a.status(),b.status());self.assertEqual(len(frames),captured['output_frames'])
            self.assertEqual(frames[-1],captured['last_frame'])
            with self.assertRaises(ValueError):b.advance_to_clock(Fraction(0))
        finally:a.close();b.close()

    def test_read_only_navigation_words_preserve_cpu_state(self):
        c=IsolatedAgc('Artemis072')
        try:
            c.advance(.02,ceil_boundary=True);before=c.status()
            self.assertEqual(c.cpu_memory(0,0o24),c.command(dict(command='memory',bank=0,address=0o24))['value'])
            self.assertEqual(before,c.status())
            for bank,address in ((-1,0),(8,0),(0,256),(True,0)):
                with self.assertRaises(ValueError):c.cpu_memory(bank,address)
            self.assertIsNone(c.fault)
        finally:c.close()

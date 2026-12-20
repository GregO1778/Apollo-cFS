"""Real LVDC PIO/MPH timing, normal reads and independent counter faults."""
import json, tempfile, unittest
from pathlib import Path
from original.lvdc_image import write_tsv
from original_runtime import Computer
from lvda_resolvers import pack

class CounterTests(unittest.TestCase):
    def execute(self, bias=(0,0), delay=5):
        c=Computer('AS512')
        self.assertTrue(hasattr(c.lib,'cpu_counter_bias'), 'Rebuild electrical adapter')
        # PIO217 starts gate. MPH consumes five cycles; CLA alternative one.
        code=[(0o12,0o217),(0o5 if delay==5 else 0o17,0o100),
              (0o12,0o353),(0o12,0o50),(0o12,0o353),(0o12,0o54),(0o10,6)]
        memory={(0,0,0,i):op|(arg<<5) for i,(op,arg) in enumerate(code)}
        memory[0,0,2,0o100]=0
        with tempfile.TemporaryDirectory() as d:
            base=Path(d)/'counter';write_tsv(str(base)+'.tsv',memory)
            self.assertEqual(c.lib.cpu_load(str(base).encode()),0)
            self.assertEqual(c.lib.cpu_counter_bias(*bias),0)
            c.command(dict(command='wire_enable'))
            c.lib.cpu_input(0o353,pack(123,123))
            c.advance(.002)
            s=json.loads(c.lib.cpu_status())
            frames=c.command(dict(command='wire_drain'))['frames']
            self.assertEqual(c.lib.cpu_counter_bias(0,0),-1)
            self.assertEqual(c.lib.cpu_load(str(base).encode()),0)
            self.assertEqual(json.loads(c.lib.cpu_status())['counter_test']['tests'],0)
        return s,[(f['address'],f['value']) for f in frames]

    def test_five_cycle_gate_and_next_normal_sample(self):
        s,f=self.execute()
        self.assertEqual(s['counter_test'],dict(tests=1,armed=0,elapsed_cycles=5,word=pack(869,869)))
        self.assertEqual(f,[(0o50,pack(869,869)),(0o54,pack(123,123))])

    def test_short_gate_does_not_return_nominal_constant(self):
        s,f=self.execute(delay=1)
        self.assertEqual(s['counter_test']['elapsed_cycles'],1)
        self.assertEqual(f[0][1],pack(174,174))

    def test_independent_counter_fault_is_observable(self):
        s,f=self.execute(bias=(-20,0))
        self.assertEqual(f[0][1],pack(849,869,True))
        self.assertEqual(f[1][1],pack(123,123))

    def test_two_failed_counters_not_hidden_by_agreement(self):
        s,f=self.execute(bias=(-869,-869))
        self.assertEqual(f[0][1],0)

if __name__=='__main__':unittest.main()

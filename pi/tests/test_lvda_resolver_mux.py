import json,tempfile,unittest
from pathlib import Path
from original_runtime import Computer
from original.lvdc_image import write_tsv
from lvda_resolvers import pack
from original_cfs_client import encode

class Multiplexer(unittest.TestCase):
    def exercise(self,delay=30):
        c=Computer('AS512');code=[]
        for port,out in ((0o353,0o50),(0o363,0o54),(0o203,0o60),(0o353,0o64)):
            code.extend([(0o12,port),(0o12,out)]+[(0o17,0o240)]*delay)
        code.append((0o10,len(code)))
        memory={(0,0,0,i):op|(a<<5) for i,(op,a) in enumerate(code)};memory[0,0,2,0o240]=0
        with tempfile.TemporaryDirectory() as d:
            base=Path(d)/'mux';write_tsv(str(base)+'.tsv',memory)
            self.assertEqual(c.lib.cpu_load(str(base).encode()),0)
            c.command(dict(command='wire_enable'));c.command(dict(command='resolver_enable'))
            self.assertEqual(c.lib.cpu_step(1),-1) # no invented uninitialized samples
            for bank in range(6):c.command(dict(command='resolver_sample',bank=bank,value=pack((bank+1)*100,(bank+1)*100)))
            before=json.loads(c.lib.cpu_status())
            self.assertEqual(c.lib.cpu_resolver_sample(6,0),-1)
            self.assertEqual(c.lib.cpu_resolver_sample(0,0x800),-1)
            self.assertEqual(c.lib.cpu_input(0o353,1),-1)
            self.assertEqual(json.loads(c.lib.cpu_status()),before)
            c.advance(.02,ceil_boundary=True)
            state=json.loads(c.lib.cpu_status());frames=c.command(dict(command='wire_drain'))['frames']
            with self.assertRaises(ValueError):c.command(dict(command='resolver_enable'))
            self.assertEqual(c.lib.cpu_load(str(base).encode()),0)
            self.assertEqual(json.loads(c.lib.cpu_status())['resolver_mux']['enabled'],0)
        return state,frames

    def test_read_previous_axis_and_switch_backup_at_instruction_boundary(self):
        s,frames=self.exercise()
        self.assertEqual([f['value'] for f in frames],[pack(x,x) for x in (300,200,100,600)])
        self.assertEqual(s['resolver_mux']['early_reads'],0)
        self.assertEqual(s['resolver_mux']['reads'],4)

    def test_early_read_retains_previous_completed_conversion(self):
        s,frames=self.exercise(0)
        self.assertEqual([f['value'] for f in frames],[pack(300,300)]*4)
        self.assertEqual(s['resolver_mux']['early_reads'],3)

    def test_timer1_primes_yaw_and_icr_selects_backup(self):
        for backup in (False,True):
            c=Computer('AS512')
            code=[(0o12,0o353),(0o12,0o50),(0o17,0o241),(0o12,0o22),
                  (0o17,0o240),(0o12,0o76)]+[(0o17,0o240)]*30+[(0o12,0o363),(0o12,0o54),(0o10,38)]
            memory={(0,0,0,i):op|(a<<5) for i,(op,a) in enumerate(code)}
            memory[0,0,2,0o240]=1;memory[0,0,2,0o241]=8 if backup else 0
            with tempfile.TemporaryDirectory() as d:
                base=Path(d)/'timer';write_tsv(str(base)+'.tsv',memory)
                self.assertEqual(c.lib.cpu_load(str(base).encode()),0)
                c.command(dict(command='wire_enable'));c.command(dict(command='resolver_enable'))
                c.lib.cpu_input(0o72,(1<<25)-1)
                for bank in range(6):c.command(dict(command='resolver_sample',bank=bank,value=pack((bank+1)*100,(bank+1)*100)))
                c.advance(.02,ceil_boundary=True)
                frames=c.command(dict(command='wire_drain'))['frames']
                self.assertEqual([f['value'] for f in frames if f['address']==0o54],[pack(600,600) if backup else pack(300,300)])
                self.assertEqual(json.loads(c.lib.cpu_status())['resolver_mux']['automatic_starts'],1)

    def test_distinct_transport_operations(self):
        self.assertEqual(encode('LVDC','resolver_enable',0,2)[5],25)
        self.assertEqual(encode('LVDC','resolver_sample',5,100)[5],26)

if __name__=='__main__':unittest.main()

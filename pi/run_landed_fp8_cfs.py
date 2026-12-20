"""Original cFS LM/FP8 barrier replay of the nominal staged ascent and coast."""
import argparse
import json
from pathlib import Path
from unittest.mock import patch
from run_lm_reference_clock_cfs_acceptance import run
from run_landed_fp8 import run_ascent, transfer
from assess_landed_fp8 import assess


class SharedFP8:
    program='FP8'

    def __init__(self,lm):
        self.lm=lm
        self.lib=self
        self.last=None

    def status(self):
        packet=self.lm.bridge.states['AGS']
        if packet['fault'] or not packet['paused']:
            raise ValueError('FP8 fault or lost pause')
        state=packet['state']
        return dict(state,cycles=packet['cycles'],input_ports=[0]*4+[state['discrete_inputs']])

    def cpu_port_packet(self,address,value):
        self.lm.bridge.command('AGS','ags_packet',address,value)
        return 0

    def cpu_input(self,address,value):
        self.lm.bridge.command('AGS','input',address,value)
        return 0

    def advance(self,seconds):
        # LM has already stepped all four computers. Sensor inputs are
        # latched for the next 20 ms barrier. Never step FP8 a second time.
        if abs(seconds-.02)>2e-5 or self.last is not None and self.lm.sequence!=self.last+1:
            raise ValueError('FP8 barrier discontinuity')
        self.last=self.lm.sequence


def flight(lm,*,powered=False):
    if powered:
        from lm_live_navigation import powered_return
        lm.bulk_wire_capture=True
        lm.batch_pipa=True
    lm.parallel_barriers=True
    with patch('original_runtime.Computer',return_value=lm):
        result=run_ascent(.02,lambda *a:print(str(a)[:110],flush=True),
                          continuous_epoch=True,landed_stack=True,
                          backup=SharedFP8(lm),early_cutoff=powered,continuation=powered_return if powered else transfer)
    if powered:
        from assess_landed_fp8 import assess_interruption
        checks=assess_interruption(result)
        return dict(passed=checks['scope_passed'] and result['continuation']['passed'],
                    assessment=checks,result=result)
    checks=assess(result)
    return dict(passed=checks['scope_passed'],assessment=checks,result=result)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    for key in ('runtime','build','output'):
        parser.add_argument('--'+key,required=True)
    parser.add_argument('--powered',action='store_true')
    args=parser.parse_args()
    report=run(args.runtime,Path(args.output),initializer=lambda lm:flight(lm,powered=args.powered),result_name='landed',build=args.build,prepare=False)
    print(report.get('error',report.get('passed')))
    raise SystemExit(not report['passed'])

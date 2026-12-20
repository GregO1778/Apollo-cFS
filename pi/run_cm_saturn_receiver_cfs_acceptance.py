"""Compare original CMC rate receiver behavior in native and cFS engines."""
import argparse,json
from c1_cfs_powered import CfsLmComputer
from cfs_barrier_batch import step_all
from cm_saturn_receiver_acceptance import execute
from run_lm_reference_clock_cfs_acceptance import run as isolated
from run_cm_rendezvous_cfs_acceptance import register_word

class ReceiverComputer(CfsLmComputer):
    def advance(self,seconds,ceil_boundary=False):
        steps=round(seconds/.02)
        if steps<1 or abs(steps*.02-seconds)>1e-8:raise ValueError('Exact shared 20 ms boundary required')
        for _ in range(steps):
            step_all(self.bridge,self.sequence+1);self.sequence+=1
            if self.sequence%5000==0:print("cFS receiver",self.sequence/50,"seconds",flush=True)
    def command(self,c):
        if c.get('command')=='optics':
            if c['axis'] not in ('shaft','trunnion') or type(c['counts']) is not int or abs(c['counts'])>8:raise ValueError('Bounded optical pulses required')
            self.bridge.command('CM','optics_batch',0o36 if c['axis']=='shaft' else 0o35,c['counts'])
            return self.status()
        return super().command(c)

def acceptance(lm):
    native=execute();print('Original native receiver complete',flush=True)
    actual=execute(ReceiverComputer(lm.bridge,'CM'))
    checks={k:native[k]==actual[k] for k in ('receiver','receiver_commands','rate_load','control_frames')}
    for key in ('cycles','pc','a','l','q','eb','fb','channel12','dsky','pgns_initialization'):
        a,b=native['final'][key],actual['final'][key]
        if key in ('pc','a','l','q','eb','fb'):a,b=register_word(a),register_word(b)
        checks['final.'+key]=a==b
    return dict(passed=native['passed'] and actual['passed'] and all(checks.values()),comparisons=checks,native=native,cfs=actual,saturn_control_connected=False,historical_flight_validated=False)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    for key in ('runtime','build','output'):p.add_argument('--'+key,required=True)
    a=p.parse_args();r=isolated(a.runtime,a.output,acceptance,'cmc_receiver',a.build,prepare=False)
    print(json.dumps(dict(passed=r['passed'],error=r.get('error'))));raise SystemExit(not r['passed'])

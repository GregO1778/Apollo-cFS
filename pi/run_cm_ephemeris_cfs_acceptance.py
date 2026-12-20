"""Original Artemis plus moving third-body CM dynamics: native/cFS parity."""
import argparse,json,hashlib
from original_runtime import Computer
from c1_cfs_powered import CfsLmComputer
from csm_control_acceptance import configuration
from csm_rcs_vehicle import CsmRcsVehicle
from run_csm_rcs_cfs_acceptance import feedback
from run_lm_reference_clock_cfs_acceptance import run as isolated

def run(c):
    c.command(dict(command='wire_enable'));config=configuration()
    config['third_body_ephemeris']=dict(frame='Synthetic central-body inertial frame',epoch='Elapsed seconds from engine start',provenance='Analytic moving-body test, not historical Apollo ephemeris',bodies=[dict(name='test-body',mu_m3_s2=1e16,records=[dict(seconds=t,position_m=[1e8,10000*t,0.],velocity_m_s=[0.,10000.,0.]) for t in (0.,10.)])])
    p=CsmRcsVehicle(config);digest=hashlib.sha256();count=0
    for _ in range(100):
        start=p.seconds;c.advance(.02,ceil_boundary=True);rows=c.command(dict(command='wire_drain'))['frames'];count+=len(rows)
        for row in rows:digest.update((json.dumps(row,sort_keys=True,separators=(',',':'))+'\n').encode())
        p.propagate(rows,c.lib.cpu_cycles(),float(c.hz))
        def pulse(a,k):
            if c.lib.cpu_pulse(a,k):raise ValueError('Physical sensor feedback rejected')
        feedback(p,p.seconds-start,pulse)
    return dict(plant=p.snapshot(),cycles=c.lib.cpu_cycles(),frames=count,output_sha256=digest.hexdigest())

def acceptance(lm):
    expected=run(Computer('Artemis072'));actual=run(CfsLmComputer(lm.bridge,'CM'))
    comparisons={k:actual[k]==expected[k] for k in expected}
    return dict(passed=all(comparisons.values()),comparisons=comparisons,native=expected,cfs=actual,historical_flight_validated=False)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('runtime','build','output'):p.add_argument('--'+k,required=True)
    a=p.parse_args();r=isolated(a.runtime,a.output,acceptance,'moving_ephemeris',a.build,prepare=False)
    print(json.dumps(dict(passed=r['passed'],error=r.get('error'))));raise SystemExit(not r['passed'])

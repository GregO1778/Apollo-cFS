"""Native/cFS original CM sensor feedback with estimated barostat faults."""
import argparse,json
from pathlib import Path
from isolated_agc import IsolatedAgc
from c1_cfs_powered import CfsLmComputer
from csm_rcs_vehicle import CsmRcsVehicle
from cm_entry_configuration import configuration as vehicle_configuration
from cm_entry_environment import estimated_configuration
from cm_earth_landing import configuration
from run_csm_rcs_cfs_acceptance import feedback
from run_lm_reference_clock_cfs_acceptance import run as isolated


def execute(computer,case):
    c=vehicle_configuration();c['position_m']=[c['radius_m']+3000.,0.,0.];c['velocity_m_s']=[-10.,0.,0.]
    c['entry_environment']=estimated_configuration();c['entry_environment']['rotation_rad_s']=[0.,0.,0.]
    c['earth_landing']=configuration();c['earth_landing']['barostat']=dict(initial_pressure_pa=0.,time_constant_s=.05,bias_pa=0.,powered=case!='unpowered',stuck_pressure_pa=0. if case=='stuck_low' else 1e5 if case=='stuck_high' else None,provenance='Estimated pressure-port fault injection, not historical calibration')
    p=CsmRcsVehicle(c);computer.command(dict(command='wire_enable'));frames=[]
    for _ in range(25):
        start=p.seconds;computer.advance(.02,ceil_boundary=True);rows=computer.command(dict(command='wire_drain'))['frames'];frames.extend(rows)
        p.propagate(rows,computer.lib.cpu_cycles(),float(computer.hz))
        def pulse(a,k):
            if computer.lib.cpu_pulse(a,k):raise ValueError('Sensor feedback rejected')
        feedback(p,p.seconds-start,pulse)
    expected=case in ('healthy','stuck_high')
    return dict(passed=(p.earth_landing.main is not None)==expected,plant=p.snapshot(),frames=frames,cycles=computer.lib.cpu_cycles())


def run(runtime,build,output):
    output=Path(output);output.mkdir(parents=True,exist_ok=False);cases={}
    for case in ('healthy','unpowered','stuck_low','stuck_high'):
        def acceptance(lm):
            computer=IsolatedAgc('Artemis072')
            try:a=execute(computer,case)
            finally:computer.close()
            b=execute(CfsLmComputer(lm.bridge,'CM'),case)
            checks={k:a[k]==b[k] for k in a}
            return dict(passed=a['passed'] and b['passed'] and all(checks.values()),comparisons=checks,native=a,cfs=b)
        cases[case]=isolated(runtime,output/case,acceptance,'barostat',build,prepare=False)
    r=dict(passed=all(v['passed'] for v in cases.values()),cases=cases,historical_landing_validated=False,full_category_c_complete=False)
    (output/'summary.json').write_text(json.dumps(r,indent=2)+'\n');return r

if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('runtime','build','output'):p.add_argument('--'+k,required=True)
    a=p.parse_args();r=run(a.runtime,a.build,a.output);print(json.dumps(dict(passed=r['passed'])));raise SystemExit(not r['passed'])

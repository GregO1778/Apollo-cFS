"""Original Artemis sensor coupling across an engineering origin transition."""
import argparse,json,math
from pathlib import Path
from original_runtime import Computer
from c1_cfs_powered import CfsLmComputer
from csm_rcs_vehicle import CsmRcsVehicle
from ephemeris_gravity import EphemerisGravity
from csm_origin_handoff import transfer
from run_csm_rcs_cfs_acceptance import feedback
from run_lm_reference_clock_cfs_acceptance import run as isolated


def execute(c):
    cfg=json.loads((Path(__file__).parent/'scenarios/cm-origin-handoff-bench.json').read_text())
    p=CsmRcsVehicle(cfg['vehicle']);d=cfg['destination'];g=EphemerisGravity(d['mu_m3_s2'],d['radius_m'],d['gravity'],d['third_body_ephemeris'])
    c.command(dict(command='wire_enable'));frames=[];record=None
    for n in range(10):
        if n==5:
            args=cfg['handoff'];t=p.seconds;a=args['origin_acceleration_m_s2']
            args['origin_position_m']=[x+.5*y*t*t for x,y in zip(args['origin_position_m'],a)]
            args['origin_velocity_m_s']=[y*t for y in a]
            before=p.navigation.snapshot();p,record=transfer(p,g,**args)
            if p.navigation.snapshot()!=before:raise ValueError('Origin handoff altered IMU state')
        start=p.seconds;c.advance(.02,ceil_boundary=True)
        rows=c.command(dict(command='wire_drain'))['frames'];frames.extend(rows)
        p.propagate(rows,c.lib.cpu_cycles(),float(c.hz))
        def pulse(a,k):
            if c.lib.cpu_pulse(a,k):raise ValueError('Physical sensor pulse rejected')
        feedback(p,p.seconds-start,pulse)
    return dict(plant=p.snapshot(),record=record,frames=frames,cycles=c.lib.cpu_cycles())


def acceptance(lm):
    a=execute(Computer('Artemis072'));b=execute(CfsLmComputer(lm.bridge,'CM'));checks={k:a[k]==b[k] for k in a}
    return dict(passed=all(checks.values()),comparisons=checks,native=a,cfs=b,historical_return_validated=False)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('runtime','build','output'):p.add_argument('--'+k,required=True)
    a=p.parse_args();r=isolated(a.runtime,a.output,acceptance,'origin_handoff',a.build,prepare=False)
    print(json.dumps(dict(passed=r['passed'],error=r.get('error'))));raise SystemExit(not r['passed'])

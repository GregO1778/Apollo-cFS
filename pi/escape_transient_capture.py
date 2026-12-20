"""Isolated component-run recorder. Binary rows are little endian float64."""
import hashlib,json,struct,sys
from pathlib import Path
from saturn_escape import SaturnEscape
from saturn_flight import SaturnFlight
from escape_crew_margin import diagnose

FIELDS='time dt mass main pitch impulse pitch_impulse canard x y z vx vy vz qw qx qy qz wx wy wz cx cy cz derivative'.split()
ROW=struct.Struct('<'+'d'*len(FIELDS))
APP=Path(__file__).resolve().parent
ROOT=APP.parents[1]
BASE=ROOT/'work/package2-20261114/d4280-whole-vehicle/configuration.json'


def sha(p):
    with p.open('rb') as stream:return hashlib.file_digest(stream,'sha256').hexdigest()


def sources():
    return {x.name:sha(x) for x in sorted(APP.glob('escape_*.py'))+[
        APP/(n+'.py') for n in ('saturn_escape','saturn_flight','staging','rigid_body','cm_pyro_power')]}


def config(case,protocol):
    if sha(BASE)!='2f69a9ca8707e437792373d92d96892b3a61bea5d8687d6bb17722cf09939e48':
        raise ValueError('Configuration mismatch')
    c=json.loads(BASE.read_bytes())
    us,fraction,delay=protocol['cases_us_fraction_delay_ms'][case]
    e=c['escape']
    e['integration_step_s']=us/1e6
    e['whole_vehicle_deployed']['incidence_fraction']=fraction
    for ch in e['circuits'].values():ch['delay_s']=delay/1000
    return c


def record(directory,case):
    protocol=directory/'protocol.json'
    c=config(case,json.loads(protocol.read_bytes()))
    base=sources()
    p=SaturnFlight(c)
    rows=[]
    binary=directory/(case+'.bin')
    prior=SaturnEscape._step_body
    with binary.open('xb',buffering=1048576) as out:
        def observe(e,b,h,atmosphere=None):
            prior(e,b,h,atmosphere)
            out.write(ROW.pack(b.seconds,h,b.mass,e.fuel,e.pitch.config['fuel_kg']-e.pitch.burned,
                e.impulse,e.pitch.impulse,float(e.canard.deployed_at is not None),
                *b.position,*b.velocity,*b.rigid.attitude,*b.rigid.rate,
                *e.mass_properties.current['center_body_m'],e.deployed_vehicle.last['rate_coefficient']))
        SaturnEscape._step_body=observe
        try:
            for i in range(6000):
                p.advance(p.seconds+.02)
                if not p.escape.released:continue
                b=next(b for b in p.bodies if b.name in ('CM_ESCAPE','CM_ABORT'))
                rows.append(dict(seconds=b.seconds,position=b.position[:],velocity=b.velocity[:],
                                 attitude=b.rigid.attitude[:],rate=b.rigid.rate[:]))
                if b.impact is not None:break
            else:raise ValueError('No contact')
        finally:SaturnEscape._step_body=prior
    plant=p.snapshot()
    result=dict(plant=plant,rows=rows,mission=diagnose(plant),source_sha256=base,
                sources_unchanged=base==sources(),protocol=sha(protocol),binary=sha(binary),fields=FIELDS)
    with (directory/(case+'.json')).open('x') as stream:json.dump(result,stream,allow_nan=False)
    print(case,len(rows),binary.stat().st_size//ROW.size,b.seconds,flush=True)


if __name__=='__main__':record(Path(sys.argv[1]),sys.argv[2])

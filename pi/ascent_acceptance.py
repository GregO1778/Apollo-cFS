"""Synthetic AGC instruction diagnostic for retained-engine handover, not flight software."""
import argparse
import hashlib
import json
import tempfile
from pathlib import Path
from descent_acceptance import configuration as descent_configuration
from lunar_environment import LunarEnvironment

def image_bytes(count=128,gimbal=False):
    # INHINT; EXTEND; READ 016; EXTEND; WRITE 011; TC 4001.
    # Channel 016 carries synthetic test commands, not a flight wiring claim.
    words=[0]*(36*1024)
    words[:6]=[0o4,0o6,0o16,0o6,0o1011,0o4001]
    return b''.join((w<<1).to_bytes(2,'big') for w in words)

def configuration(surface_contact=False,variable_mass=False,moving_mass=False):
    if moving_mass:
        if surface_contact:raise ValueError("Moving mass diagnostic has independent geometry")
        from moving_mass_acceptance import configuration as moving_configuration
        return moving_configuration()
    c=descent_configuration(separation=True)
    c['attached_stage']['fuel_kg']=0
    c['ascent_engine']=dict(thrust_n=15000,isp_s=300,control='selected',provenance='Synthetic handover diagnostic; not Apollo calibration')
    if surface_contact:
        c['altitude_m']=1
        c['attached_stage']['separation_impulse_body_n_s']=[0,0,1000]
    if variable_mass:
        def diagonal(v):return [[v if i==j else 0. for j in range(3)] for i in range(3)]
        provenance='Synthetic fixed-COM rotating handover; not Apollo calibration'
        c['body_rate_rad_s']=[.01,.02,.03]
        c['rigid_body']=dict(inertia_kg_m2=diagonal(1600),external_body_torque_nm=[0,0,0],thrust_lever_body_m=[0,0,0],provenance=provenance)
        c['attached_stage']['rigid_separation']=dict(retained_inertia_kg_m2=diagonal(1100),released_inertia_kg_m2=diagonal(500),com_separation_body_m=[0,0,0],application_point_body_m=[0,0,0],provenance=provenance)
        c['mass_properties']=dict(retained_dry_inertia_kg_m2=diagonal(1000),main_fuel_inertia_per_kg_m2=diagonal(10),rcs_fuel_inertia_per_kg_m2=diagonal(1),stage_dry_inertia_kg_m2=diagonal(500),stage_fuel_inertia_per_kg_m2=diagonal(2),provenance=provenance)
    return c

def procedure():
    events=[dict(at=0,computer='LM',action='input',address=0o30,value=0)]
    for at,value in [(0,0o10000),(.3,0o20000),(.4,0o10000),(.8,0o20000)]:
        events.append(dict(at=at,computer='LM',action='input',address=0o16,value=value))
    for at,value in [(.6,1),(.7,0)]:
        events.append(dict(at=at,computer='LM',action='input_bit',address=(2<<9)|0o30,value=value))
    events.sort(key=lambda e:e['at'])
    return dict(name='SYNTHETIC AGC retained-engine acquisition and arm diagnostic',duration=1,events=events,
                checks=[dict(at=.02,computer='LM',path=['state','channel11'],equals=0o10000),
                        dict(at=.32,computer='LM',path=['state','channel11'],equals=0o20000),
                        dict(at=.42,computer='LM',path=['state','channel11'],equals=0o10000)])

def write_fixtures(directory,count=128,gimbal=False,separation=True,surface_contact=False,variable_mass=False,moving_mass=False):
    directory=Path(directory);directory.mkdir(parents=True,exist_ok=True)
    # Common runner filenames preserve the existing isolated runtime protocol.
    for name,value in [('descent-diagnostic.json',configuration(surface_contact,variable_mass,moving_mass)),('descent-diagnostic-procedure.json',procedure())]:
        (directory/name).write_text(json.dumps(value,indent=2)+'\n',encoding='utf-8')
    (directory/'descent-diagnostic.bin').write_bytes(image_bytes())

def native(surface_contact=False,variable_mass=False,moving_mass=False):
    from original_runtime import Computer
    from procedure_schedule import tick
    computer=Computer('Luminary210');model=LunarEnvironment(configuration(surface_contact,variable_mass,moving_mass));trace=[]
    scheduled={}
    for e in procedure()['events']:scheduled.setdefault(tick(e['at']),[]).append(e)
    with tempfile.TemporaryDirectory() as d:
        image=Path(d)/'ascent-diagnostic.bin';image.write_bytes(image_bytes())
        assert computer.lib.cpu_load(str(image).encode())==0
        for i in range(50):
            for e in scheduled.get(i,[]):
                if e['action']=='input':rc=computer.lib.cpu_input(e['address'],e['value'])
                else:rc=computer.lib.cpu_input_bit(e['address']&511,e['address']>>9,e['value'])
                assert rc==0
            if i==10:
                model.separate();model.stage_events[-1]['command_source']='scenario schedule'
            state=computer.status()
            channel=(state['channel33']|0o140)&~(0o40 if model.radar.position==1 else 0o100)
            assert computer.lib.cpu_input(0o33,channel)==0
            for r in model.radar_samples():assert computer.lib.cpu_radar(r['selection'],r['word'],int(r['good']),int(r['high_scale']))==0
            signals=model.step(.02,0o777777,state)
            for axis,pulses in enumerate(signals['pipa']):
                for _ in range(abs(pulses)):assert computer.lib.cpu_pulse(0o37+axis,1 if pulses>0 else 3)==0
            computer.advance(.02,ceil_boundary=True)
            trace.append(dict(sequence=i+1,vehicle=model.snapshot(),lm_state=computer.status()))
    assert all(not t['vehicle']['engine_on'] for t in trace[:21])
    assert sum(t['vehicle']['engine_on'] for t in trace[21:30])>=8
    assert all(not t['vehicle']['engine_on'] for t in trace[30:35])
    assert sum(t['vehicle']['engine_on'] for t in trace[35:41])>=5
    assert all(not t['vehicle']['engine_on'] for t in trace[41:])
    assert model.pipa[2].total>0 and model.fuel<10 and model.stage.fuel==0
    assert abs(10-model.fuel-model.ascent_engine.burned)<1e-12
    if surface_contact:
        assert model.released_body.impact and model.elapsed>model.released_body.seconds
        impacted=[t['vehicle']['released_body'] for t in trace if t['vehicle']['released_body'] and t['vehicle']['released_body'].get('terminal')]
        assert len(impacted)>5 and all(s==impacted[0] for s in impacted)
        assert any(t['vehicle']['engine_on'] for t in trace if t['vehicle']['released_body'] and t['vehicle']['released_body'].get('terminal'))
    if variable_mass and not moving_mass:
        assert abs(model.rigid.inertia[0][0]-(1000+10*model.fuel))<1e-9
        assert all(abs(a-b)<1e-12 for a,b in zip(model.rate,[.01,.02,.03]))
    if moving_mass:
        assert model.mass_geometry and not model.mass_geometry['attached']
        assert model.mass_geometry['center_body_m']!=model.initial_mass_center
    # This minimal INHINT rope does not service the AGC interrupt watchdog.
    # Report output gaps rather than claiming continuous flight-mode operation.
    command_gaps=[t['sequence'] for t in trace if t['lm_state']['channel11']==0]
    for i in list(range(21,30))+list(range(35,41)):
        assert trace[i]['vehicle']['engine_on']==bool(trace[i-1]['lm_state']['channel11']&0o10000)
    return dict(passed=True,profile='synthetic AGC READ/WRITE instructions and ascent handover',handover=True,
                **({'surface_contact':True} if surface_contact else {}),
                **({'variable_mass':True} if variable_mass or moving_mass else {}),
                **({'moving_mass':True} if moving_mass else {}),
                command_gap_boundaries=command_gaps,interrupt_watchdog_serviced=False,
                count=128,gimbal=False,separation=True,separate_at=.2,
                original_flight_program_validated=False,flight_calibration_verified=False,full_mission_validated=False,
                diagnostic_image_sha256=hashlib.sha256(image_bytes()).hexdigest(),vehicle=model.snapshot(),trace=trace,lm_state=computer.status())

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',required=True,type=Path);p.add_argument('--surface-contact',action='store_true');p.add_argument('--variable-mass',action='store_true');p.add_argument('--moving-mass',action='store_true');a=p.parse_args()
    a.output.write_text(json.dumps(native(a.surface_contact,a.variable_mass,a.moving_mass),indent=2)+'\n',encoding='utf-8')
    print('PASS: 50 original-engine synthetic ascent handover boundaries')

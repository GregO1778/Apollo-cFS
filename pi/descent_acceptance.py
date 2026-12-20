"""Executed-instruction DPS bench; never a historical descent-mode validation.

Uses a separate synthetic rope. Original Luminary remains untouched. Native
and cFS vehicle runners use the same 20 ms, radar and PIPA delivery ordering.
"""
import argparse,hashlib,json,tempfile
from pathlib import Path
from lunar_environment import LunarEnvironment
from vehicle_dynamics_acceptance import compare

def image_bytes(count=128,gimbal=False):
    if type(count) is not int or count==0 or abs(count)>0o37777:raise ValueError('Nonzero signed throttle count required')
    words=[0]*(36*1024)
    # INHINT; CA count; TS THRUST; CA BIT4; EXTEND; WOR 14;
    # CA ENGINEON; EXTEND; WRITE 11; TC 4006 (retain engine command).
    code=[0o4,0o34020,0o54055,0o34021,0o6,0o5014,0o34022,0o6,0o1011,0o4006]
    if gimbal:code=code[:6]+[0o34023,0o6,0o1012]+code[6:]
    words[:len(code)]=code
    words[0o20:0o23]=[count if count>0 else (~(-count)&0o77777),0o10,0o10000]
    words[0o23]=0o5000 if gimbal else 0
    return b''.join((w<<1).to_bytes(2,'big') for w in words)

def configuration(gimbal=False,separation=False):
    if gimbal and separation:raise ValueError('Powered stage fuel with rigid gimbal dynamics is not implemented')
    c=dict(armed=True,main_engine_control='pgns',dry_mass_kg=10000,fuel_kg=100,
        descent_engine=dict(max_thrust_n=40000,isp_s=300,fraction_per_pulse=.001,initial_fraction=.5,minimum_fraction=.1,response_s=.1,
                            provenance='Synthetic DPS acceptance values, not flight calibration'),
        rigid_body=dict(inertia_kg_m2=[[20000,0,0],[0,20000,0],[0,0,20000]],external_body_torque_nm=[0,0,0],thrust_lever_body_m=[.2,0,0],provenance='Synthetic thrust lever and inertia'),
        instrument_locations=dict(pipa_body_m=[.2,0,0],asa_body_m=[0,.2,0],provenance='Synthetic sensor mounts'))
    if gimbal:
        c['descent_gimbal']=dict(enabled=True,rate_rad_s=.1,limit_rad=.05,initial_angles_rad=[0,0],pitch_axis_body=[0,1,0],roll_axis_body=[1,0,0],provenance='Synthetic gimbal geometry and motion; not flight calibration')
        c['rigid_body']['thrust_lever_body_m']=[0,0,-1]
    if separation:
        c.pop('rigid_body');c.pop('instrument_locations')
        c.update(dry_mass_kg=2500,fuel_kg=10,attached_stage=dict(name='Synthetic descent stage',dry_mass_kg=500,fuel_kg=.2,separation_impulse_body_n_s=[30,0,0],carries_landing_radar=True,carries_descent_engine=True))
    return c

def procedure(gimbal=False):
    events=[]
    for at,bit,value in [(0,9,0),(0,2,0),(0,4,0),(.4,9,1),(.6,9,0),(.8,2,1)]:
        events.append(dict(at=at,computer='LM',action='input_bit',address=(bit<<9)|0o30,value=value))
    if gimbal:
        for at,value in [(0,1),(.2,0),(.3,1)]:events.append(dict(at=at,computer='LM',action='input_bit',address=(8<<9)|0o32,value=value))
        events.sort(key=lambda e:e['at'])
    return dict(name='DIAGNOSTIC ROPE ONLY: DPS throttle, authority, arm and response',duration=1,events=events,
                checks=[dict(at=.02,computer='LM',path=['state','channel11'],equals=0o10000)])

def native(count=128,gimbal=False,separation=False):
    from original_runtime import Computer
    from procedure_schedule import tick
    computer=Computer('Luminary210');model=LunarEnvironment(configuration(gimbal,separation));trace=[]
    with tempfile.TemporaryDirectory() as d:
        image=Path(d)/'dps-diagnostic.bin';image.write_bytes(image_bytes(count,gimbal))
        assert computer.lib.cpu_load(str(image).encode())==0
        scheduled={}
        for e in procedure(gimbal)['events']:scheduled.setdefault(tick(e['at']),[]).append(e)
        for i in range(50):
            for e in scheduled.get(i,[]):assert computer.lib.cpu_input_bit(e['address']&511,e['address']>>9,e['value'])==0
            if separation and i==25:
                model.separate();model.stage_events[-1]['command_source']='scenario schedule'
            state=computer.status()
            channel=(state['channel33']|0o140)&~(0o40 if model.radar.position==1 else 0o100)
            assert computer.lib.cpu_input(0o33,channel)==0
            for r in model.radar_samples():assert computer.lib.cpu_radar(r['selection'],r['word'],int(r['good']),int(r['high_scale']))==0
            signals=model.step(.02,0o777777,state)
            for axis,pulses in enumerate(signals['pipa']):
                for _ in range(abs(pulses)):assert computer.lib.cpu_pulse(0o37+axis,0 if pulses>0 else 2)==0
            computer.advance(.02,ceil_boundary=True)
            trace.append(dict(sequence=i+1,vehicle=model.snapshot(),lm_state=computer.status()))
    state=computer.status();engine=model.descent_engine
    assert model.pipa[2].total>0
    if separation:
        assert model.fuel==10 and model.stage.fuel==0 and model.propulsion_detached
        assert any(x['vehicle']['engine_on'] for x in trace[:25])
        assert all(not x['vehicle']['engine_on'] for x in trace[25:])
    else:assert model.fuel<100 and abs(model.rate[1])>0
    assert engine.pulses*count>0 and state['throttle']['zero']>0
    assert state['throttle']['negative' if count>0 else 'positive']==0
    # Actual force retains a shutdown tail; the response decreases after disarm.
    if not separation:assert trace[-1]['vehicle']['descent_engine']['response_fraction']<trace[39]['vehicle']['descent_engine']['response_fraction']
    if gimbal:
        assert model.descent_gimbal.angles==[.05,.05]
        assert trace[9]['vehicle']['descent_gimbal']['angles_rad']==trace[14]['vehicle']['descent_gimbal']['angles_rad']
        assert model.pipa[0].total>0 and model.pipa[1].total<0
    return dict(passed=True,profile='synthetic DPS instructions in original AGC engine',count=count,gimbal=gimbal,separation=separation,
                original_flight_program_validated=False,flight_calibration_verified=False,full_mission_validated=False,
                diagnostic_image_sha256=hashlib.sha256(image_bytes(count,gimbal)).hexdigest(),vehicle=model.snapshot(),trace=trace,lm_state=state)

def compare_cfs(reference,actual):
    if not reference.get('passed') or not actual.get('completed') or not actual.get('all_computers_paused'):raise ValueError('Complete paused evidence required')
    if len(reference['trace'])!=50 or len(actual['trace'])!=50:raise ValueError('All fifty boundaries required')
    compare(reference['vehicle'],actual['vehicle'])
    for a,b in zip(reference['trace'],actual['trace']):
        if a['sequence']!=b['sequence']:raise ValueError('Trace sequence mismatch')
        compare(a['vehicle'],b['vehicle'])
    for k in ('throttle','channel14','channel11'):
        compare(reference['lm_state'][k],actual['computers']['LM']['state'][k],k)
    if reference.get('gimbal'):
        for k in ('channel12','channel32'):compare(reference['lm_state'][k],actual['computers']['LM']['state'][k],k)
    if reference.get('radar_control'):
        compare(reference['lm_state']['radar']['cdu'],actual['computers']['LM']['state']['radar']['cdu'],'radar CDU')
    if not actual.get('procedure',{}).get('passed'):raise ValueError('cFS procedure checks failed')
    return dict(passed=True,matched_boundaries=50,original_flight_program_validated=False,flight_calibration_verified=False,full_mission_validated=False)

def write_fixtures(directory,count=128,gimbal=False,separation=False):
    directory=Path(directory);directory.mkdir(parents=True,exist_ok=True)
    for name,value in [('descent-diagnostic.json',configuration(gimbal,separation)),('descent-diagnostic-procedure.json',procedure(gimbal))]:
        (directory/name).write_text(json.dumps(value,indent=2)+'\n',encoding='utf-8')
    (directory/'descent-diagnostic.bin').write_bytes(image_bytes(count,gimbal))

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--native',action='store_true');p.add_argument('--count',type=int,default=128)
    p.add_argument('--gimbal',action='store_true')
    p.add_argument('--separation',action='store_true',help='Stage-owned fuel exhaustion followed by release at 0.5 seconds')
    p.add_argument('--reference',type=Path);p.add_argument('--compare',type=Path);p.add_argument('--output',type=Path)
    p.add_argument('--write-fixtures',type=Path);p.add_argument('--prepare-runtime',nargs=2,metavar=('SOURCE','DESTINATION'))
    a=p.parse_args()
    if a.write_fixtures:write_fixtures(a.write_fixtures,a.count,a.gimbal,a.separation)
    elif a.prepare_runtime:
        from prepare_propulsion_diagnostic import prepare
        print(json.dumps(prepare(*a.prepare_runtime,diagnostic_image=image_bytes(a.count,a.gimbal),profile='SYNTHETIC DPS DIAGNOSTIC — NOT LUMINARY FLIGHT SOFTWARE'),indent=2))
    else:
        if not a.output:p.error('--output required')
        if a.native:r=native(a.count,a.gimbal,a.separation)
        elif a.reference and a.compare:r=compare_cfs(json.loads(a.reference.read_text()),json.loads(a.compare.read_text()))
        else:p.error('Choose native, comparison, fixture export or isolated runtime preparation')
        a.output.write_text(json.dumps(r,indent=2)+'\n',encoding='utf-8');print('PASS: DPS instruction diagnostic')

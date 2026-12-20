"""Synthetic AGC instruction/actuator diagnostic, NOT original flight-program validation.

The fixture is a separate rope image. Never overwrite a flight image with it.
Run native checks as a standalone process because AGC engine globals are local.
"""
import argparse,hashlib,json,tempfile
from pathlib import Path
from lunar_environment import LunarEnvironment
from vehicle_dynamics_acceptance import compare
ROOT=Path(__file__).resolve().parent

def image_bytes():
    # The pinned loader reads bank 2 first and strips bit zero. No parity bits
    # set is its documented software-format convention. INHINT prevents the
    # empty interrupt vectors being used by this isolated instruction fixture.
    words=[0]*(36*1024)
    code=[0o4,0o34020,0o6,0o1005,0o34021,0o6,0o1006,0o34022,0o6,0o1011,0o4001]
    words[:len(code)]=code;words[0o20:0o23]=[1,0,0o10000]
    return b''.join((word<<1).to_bytes(2,'big') for word in words)

def configuration():
    return dict(armed=True,main_engine_control='pgns',dry_mass_kg=2500,fuel_kg=10,
        rigid_body=dict(inertia_kg_m2=[[10000,0,0],[0,10000,0],[0,0,10000]],external_body_torque_nm=[0,0,0],thrust_lever_body_m=[0,0,0],provenance='Synthetic actuator diagnostic'),
        instrument_locations=dict(pipa_body_m=[.2,0,0],asa_body_m=[0,.2,0],provenance='Synthetic retained mounts'),
        rcs=dict(fuel_kg=2,enabled=True,provenance='Synthetic channel-to-force mapping, not historical LM geometry',jets=[dict(name='Diagnostic jet',channel=5,bit=1,direction_body=[0,1,0],location_body_m=[1,0,0],thrust_n=100,isp_s=200,time_constant_s=.04)]))

def procedure():
    events=[]
    for at,bit,value in [(0,9,0),(0,2,0),(.4,9,1),(.6,9,0),(.8,2,1)]:
        events.append(dict(at=at,computer='LM',action='input_bit',address=(bit<<9)|0o30,value=value))
    return dict(name='DIAGNOSTIC ROPE ONLY: actuator ownership and engine arm transitions',duration=1,events=events,
        checks=[dict(at=.02,computer='LM',path=['state',k],equals=v) for k,v in [('channel5',1),('channel6',0),('channel11',0o10000)]])

def native():
    from original_runtime import Computer
    from procedure_schedule import tick
    computer=Computer('Luminary210');model=LunarEnvironment(configuration());trace=[]
    with tempfile.TemporaryDirectory() as directory:
        image=Path(directory)/'actuator-diagnostic.bin';image.write_bytes(image_bytes())
        assert computer.lib.cpu_load(str(image).encode())==0
        scheduled={}
        for e in procedure()['events']:scheduled.setdefault(tick(e['at']),[]).append(e)
        for i in range(50):
            for e in scheduled.get(i,[]):assert computer.lib.cpu_input_bit(0o30,e['address']>>9,e['value'])==0
            state=computer.status()
            channel=(state['channel33']|0o140)&~(0o40 if model.radar.position==1 else 0o100)
            assert computer.lib.cpu_input(0o33,channel)==0
            for r in model.radar_samples():assert computer.lib.cpu_radar(r['selection'],r['word'],int(r['good']),int(r['high_scale']))==0
            signals=model.step(.02,0o777777,state)
            for axis,count in enumerate(signals['pipa']):
                for _ in range(abs(count)):assert computer.lib.cpu_pulse(0o37+axis,1 if count>0 else 3)==0
            computer.advance(.02,ceil_boundary=True)
            trace.append(dict(sequence=i+1,vehicle=model.snapshot(),input30=state['channel30'],output11=state['channel11']))
    state=computer.status()
    assert state['channel5']==1 and state['channel6']==0 and state['channel11']==0o10000
    assert model.rcs.fuel<2 and model.fuel<10 and model.rate[2]>0 and not model.engine
    # This deliberately tiny fixture does not service the AGC restart monitors.
    # Their occasional output clearing is retained in both traces, not patched
    # out of the engine or misrepresented as nominal flight-program behavior.
    assert any(x['vehicle']['engine_on'] for x in trace[1:20])
    assert all(not x['vehicle']['engine_on'] for x in trace[20:30])
    assert any(x['vehicle']['engine_on'] for x in trace[30:40])
    assert all(not x['vehicle']['engine_on'] for x in trace[40:])
    return dict(passed=True,profile='synthetic instruction fixture in original AGC engine',original_flight_program_validated=False,full_mission_validated=False,
        diagnostic_image_sha256=hashlib.sha256(image_bytes()).hexdigest(),vehicle=model.snapshot(),trace=trace,lm_state=state)

def compare_cfs(reference,actual):
    if not reference['passed'] or not actual['completed'] or not actual['all_computers_paused']:raise ValueError('Complete paused evidence required')
    compare(reference['vehicle'],actual['vehicle'])
    if len(reference['trace'])!=len(actual['trace']):raise ValueError('Trace length mismatch')
    for a,b in zip(reference['trace'],actual['trace']):
        if a['sequence']!=b['sequence']:raise ValueError('Trace sequence mismatch')
        compare(a['vehicle'],b['vehicle'])
    for key in ('channel5','channel6','channel11'):
        if actual['computers']['LM']['state'][key]!=reference['lm_state'][key]:raise ValueError('LM output mismatch')
    if not actual.get('procedure',{}).get('passed'):raise ValueError('cFS procedure checks failed')
    return dict(passed=True,matched_boundaries=len(reference['trace']),original_flight_program_validated=False,full_mission_validated=False)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--native',action='store_true');p.add_argument('--reference',type=Path);p.add_argument('--compare',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.native:r=native()
    elif a.reference and a.compare:r=compare_cfs(json.loads(a.reference.read_text()),json.loads(a.compare.read_text()))
    else:p.error('Choose --native or --reference with --compare')
    a.output.write_text(json.dumps(r,indent=2)+'\n',encoding='utf-8');print('PASS: synthetic propulsion diagnostic')

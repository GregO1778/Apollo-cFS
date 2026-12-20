"""Executed AGC command-to-antenna-to-resolver diagnostic; separate synthetic rope."""
import argparse,hashlib,json,tempfile
from pathlib import Path
from category_d_acceptance import configuration as base_configuration
from lunar_environment import LunarEnvironment

def image_bytes(count=128,gimbal=False):
    words=[0]*(36*1024)
    # A separate diagnostic rope services TIME3 interrupts and NEWJOB so that
    # real engine restart protection remains enabled throughout the test.
    words[0]=0o4100
    for vector in range(0o4,0o54,4):words[vector]=0o4200
    code=[];labels={};fixups=[]
    def emit(*items):code.extend(items)
    def label(name):labels[name]=0o4100+len(code)
    def jump(name):fixups.append((len(code),name));emit(0)
    emit(0o4,0o34306,0o54026,0o34300,0o6,0o1012,
         0o34301,0o54054,0o34302,0o54053,0o34303,0o6,0o1014,0o3)
    label('loop')
    emit(0o6,0o17,0o54100,0o6,0o1012,0o30100,0o74304,0o10000)
    jump('zero');jump('loop');jump('loop');jump('loop')
    label('zero');emit(0o34305,0o54035,0o54036);jump('loop')
    for index,name in fixups:code[index]=labels[name]
    words[0o100:0o100+len(code)]=code
    words[0o200:0o206]=[0o54010,0o34306,0o54026,0o30067,0o30010,0o50017]
    words[0o300:0o307]=[2,50,0o77777^25,0o6000,1,0,0o37770]
    return b"".join((w<<1).to_bytes(2,"big") for w in words)

def configuration():
    c=base_configuration();c["body_rate_rad_s"]=[0,0,0]
    c["radar"]["rendezvous_acquisition"]["lgc_control"]=dict(
        rate_deg_s_per_count=[.02,.02],rate_time_constant_s=[.02,.02],
        resolver_sign=[1,1],resolver_zero_deg=[0,0],
        resolver_rate_counts_s=6400,provenance="Synthetic rate response, mount and resolver calibration")
    return c

def procedure():
    return dict(name="Synthetic LGC antenna command and resolver loop",duration=1,
        events=[dict(at=t,computer="LM",action="input",address=0o17,value=v)
                for t,v in [(0,2),(.4,0o20002),(.6,0o20003),(.64,0o20002)]],
        checks=[dict(at=.02,computer="LM",path=["state","radar","cdu","error_counts",0],equals=50),
                dict(at=.02,computer="LM",path=["state","radar","cdu","error_counts",1],equals=-25),
                dict(at=.62,computer="LM",path=["state","radar","cdu","zero"],equals=True),
                dict(at=.62,computer="LM",path=["state","radar","cdu","angles",0],equals=0),
                dict(at=1,computer="LM",path=["state","radar","cdu","zero_assertions"],equals=1),
                dict(at=1,computer="LM",path=["state","radar","cdu","error_counts",0],equals=0)])

def write_fixtures(directory,count=128,gimbal=False,separation=False):
    p=Path(directory);p.mkdir(parents=True,exist_ok=True)
    for name,data in [("descent-diagnostic.json",configuration()),("descent-diagnostic-procedure.json",procedure())]:
        (p/name).write_text(json.dumps(data,indent=2)+"\n",encoding="utf-8")
    (p/"descent-diagnostic.bin").write_bytes(image_bytes())

def native():
    from original_runtime import Computer
    c=Computer("Luminary210");model=LunarEnvironment(configuration());trace=[]
    events={round(e["at"]*50):e["value"] for e in procedure()["events"]}
    with tempfile.TemporaryDirectory() as folder:
        p=Path(folder)/"radar-control.bin";p.write_bytes(image_bytes())
        assert c.lib.cpu_load(str(p).encode())==0
        for i in range(50):
            if i in events:assert c.lib.cpu_input(0o17,events[i])==0
            state=c.status();model.radar.bind_lgc(state)
            channel=((state["channel33"]|0o140)&~0o40)&~2
            assert c.lib.cpu_input(0o33,channel)==0
            for r in model.radar_samples():
                assert c.lib.cpu_radar(r["selection"],r["word"],int(r["good"]),int(r["high_scale"]))==0
            for address,counts in zip((0o36,0o35),model.radar.resolver_feedback(model.elapsed)):
                if counts:assert c.lib.cpu_radar_resolver(address,counts)==0
            signals=model.step(.02,0o777777,state)
            for axis,pulses in enumerate(signals["pipa"]):
                for _ in range(abs(pulses)):assert c.lib.cpu_pulse(0o37+axis,0 if pulses>0 else 2)==0
            c.advance(.02,ceil_boundary=True)
            assert c.lib.cpu_input_read(0o77)==0, "Diagnostic triggered an AGC hardware alarm"
            trace.append(dict(sequence=i+1,vehicle=model.snapshot(),lm_state=c.status()))
    assert trace[0]["lm_state"]["radar"]["cdu"]["error_counts"]==[50,-25]
    assert trace[18]["vehicle"]["radar"]["rendezvous_acquisition"]["gimbal"]["shaft_trunnion_deg"][0]>.3
    assert trace[18]["lm_state"]["radar"]["cdu"]["angles"][0]>20
    assert trace[30]["lm_state"]["radar"]["cdu"]["angles"]==[0,0]
    assert trace[-1]["lm_state"]["radar"]["cdu"]["zero_assertions"]==1
    assert trace[-1]["lm_state"]["radar"]["cdu"]["error_counts"]==[0,0]
    assert trace[-1]["vehicle"]["radar"]["rendezvous_acquisition"]["data_good"]
    return dict(passed=True,radar_control=True,count=128,gimbal=False,separation=False,
        diagnostic_image_sha256=hashlib.sha256(image_bytes()).hexdigest(),
        vehicle=model.snapshot(),trace=trace,lm_state=c.status(),
        original_flight_program_validated=False,flight_calibration_verified=False)

if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--output",required=True,type=Path);a=p.parse_args()
    a.output.write_text(json.dumps(native(),indent=2)+"\n",encoding="utf-8")
    print("PASS: commanded antenna rate, resolver feedback, auto-track gating and zero/reacquisition")

"""Executed CM/LM CDU-output acceptance, using a separate diagnostic image."""
import argparse
import ctypes
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile
import time

EXPECTED=[(0o172,7),(0o171,0o77772),(0o34,0o1234),(0o35,0o567)]

def image_bytes():
    words=[0]*(36*1024)
    code=[0o4,0o34040,0o54036,0o34041,0o54035,
          0o34042,0o54054,0o34043,0o54053,0o34044,0o6,0o1014,
          0o30036,0o6,0o1034,0o30035,0o6,0o1035,0o34045,0o4022]
    words[:len(code)]=code
    words[0o40:0o45]=[0o1234,0o567,7,0o77772,0o6000]
    return b"".join((w<<1).to_bytes(2,"big") for w in words)

def check(events):
    actual=[(e["address"],e["value"]) for e in events if e["address"] in (0o171,0o172,0o34,0o35)]
    if actual!=EXPECTED:raise ValueError("CDU command/angle preservation mismatch: "+repr(actual))

def native():
    from original_runtime import Computer
    result={}
    with tempfile.TemporaryDirectory() as folder:
        p=Path(folder)/"cdu.bin";p.write_bytes(image_bytes())
        for label,program in (("LM","Luminary210"),("CM","Artemis072")):
            c=Computer(program)
            if c.lib.cpu_load(str(p).encode()) or c.lib.cpu_wire_enable(1):raise RuntimeError("Native setup failed")
            c.advance(.02,ceil_boundary=True)
            events=[]
            a=ctypes.c_uint();v=ctypes.c_uint();cy=ctypes.c_ulonglong();seq=ctypes.c_ulonglong()
            while True:
                rc=c.lib.cpu_wire_pop(ctypes.byref(a),ctypes.byref(v),ctypes.byref(cy),ctypes.byref(seq))
                if rc<0:raise RuntimeError("Wire capture fault")
                if not rc:break
                events.append(dict(address=a.value,value=v.value,cycle=cy.value,sequence=seq.value))
            check(events);result[label]=events
    return result

def cfs(runtime,output,reference):
    from prepare_propulsion_diagnostic import prepare
    from isolated_cfs import DiagnosticIsolation
    from cfs_vehicle import Bridge
    runtime=Path(runtime).resolve();output=Path(output).resolve()
    if output.exists():raise ValueError("Choose a new evidence directory")
    images={name:hashlib.sha256((runtime/"cf"/name).read_bytes()).hexdigest()
            for name in ("Luminary210.bin","Artemis072.bin")}
    output.mkdir(parents=True)
    process=None;bridge=None
    with tempfile.TemporaryDirectory(prefix="apollo-cdu-") as folder:
        copied=Path(folder)/"cpu1"
        metadata=prepare(runtime,copied,diagnostic_image=image_bytes(),profile="SYNTHETIC CDU OUTPUT DIAGNOSTIC")
        (copied/"cf/Artemis072.bin").write_bytes(image_bytes())
        isolation=DiagnosticIsolation()
        try:
            with (output/"runtime.log").open("w") as log:
                process=isolation.start(copied,log)
                deadline=time.monotonic()+20
                while "OPERATIONAL" not in (output/"runtime.log").read_text(errors="replace"):
                    if process.poll() is not None:raise RuntimeError("CDU diagnostic core exited")
                    if time.monotonic()>deadline:raise TimeoutError("CDU diagnostic startup")
                    time.sleep(.1)
                metadata["isolation"]=isolation.evidence(process)
                bridge=Bridge();bridge.wait(lambda:len(bridge.states)==4)
                if any(s["cycles"] or not s["paused"] or s["fault"] for s in bridge.states.values()):
                    raise ValueError("Fresh paused fleet required")
                actual={}
                for name in ("LM","CM"):
                    bridge.command(name,"wire_enable")
                    bridge.command(name,"step",1,2)
                    events=[]
                    for _ in range(100):
                        bridge.command(name,"wire_pop")
                        state=bridge.states[name]
                        if not state["wire_available"]:break
                        events.append(dict(address=state["wire_address"],value=state["wire_value"],
                                           cycle=state["wire_cycle"],sequence=state["wire_sequence"]))
                    else:raise ValueError("Unexpected unbounded wire stream")
                    check(events)
                    if events!=reference[name]:raise ValueError("Native/cFS wire event mismatch")
                    actual[name]=events
                if any(s["cycles"] for n,s in bridge.states.items() if n in ("AGS","LVDC")):
                    raise ValueError("Unrelated computer advanced")
                if not all(s["paused"] and not s["fault"] for s in bridge.states.values()):
                    raise ValueError("Final fleet not safely paused")
                result=dict(passed=True,computers=actual,original_flight_program_validated=False,
                            hardware_pulse_timing_modeled=False,metadata=metadata,
                            runtime_sha256={name:hashlib.sha256((runtime/"cf"/name).read_bytes()).hexdigest()
                                           for name in ("orig_cm.so","orig_lm.so")})
                (output/"result.json").write_text(json.dumps(result,indent=2)+"\n")
                return result
        finally:
            if bridge:bridge.close()
            if process and process.poll() is None:
                process.terminate()
                try:process.wait(timeout=10)
                except subprocess.TimeoutExpired:process.kill();process.wait(timeout=10)
            for name,digest in images.items():
                if hashlib.sha256((runtime/"cf"/name).read_bytes()).hexdigest()!=digest:
                    raise RuntimeError("Source flight image changed")

if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--output",required=True,type=Path)
    p.add_argument("--runtime",type=Path);args=p.parse_args()
    reference=native()
    if args.runtime:cfs(args.runtime,args.output,reference)
    else:args.output.write_text(json.dumps(dict(passed=True,computers=reference,original_flight_program_validated=False),indent=2)+"\n")
    print("PASS: CM and LM command counters drain; angle feedback preserved")


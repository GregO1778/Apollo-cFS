"""Original AR100 counter acceptance through the real cFS command bridge.

Run inside a private network namespace. A disposable, isolated IPC runtime
executes a modern handshake driver around the unchanged flight subroutine.
This is an interface/component test; it is not a flight-mode launch.
"""
import argparse
from contextlib import ExitStack
import hashlib
import json
from pathlib import Path
import shutil
import tempfile
import time
from cfs_console_service import stop_children
from cfs_vehicle import Bridge, check_barrier
from isolated_cfs import DiagnosticIsolation
from original.lvdc_image import read_tsv, write_tsv
from original.telemetry import signed_word
from original_runtime import Computer
from lvda_accelerometer_acceptance import cases, write_harness
from saturn_sequence_acceptance import FOLDER


def write_stream_harness(path):
    write_harness(path)
    memory=read_tsv(path);archive=read_tsv(FOLDER/'LVDC-AS512.tsv')
    slots=[i for i in range(0o200,0o400)
           if all((m,0o17,s,i) not in memory for m in (2,3) for s in range(3))]
    if not slots:raise ValueError('No free diagnostic handshake datum')
    gate=slots[0]
    # Wait for a new input sequence on diagnostic PIO173, then call AR100.
    words=[0o17740,(0o173<<5)|0o12,(gate<<5)|0o22,(5<<5)|0o4,(1<<5)|0o10,
           (0o173<<5)|0o12,(gate<<5)|0o33,(0o127<<5)|0o12,(0o40<<5)|0o33,
           (0o117<<5)|0o12,0o12240,(0o150<<5)|0o12,0o17677,
           (0o154<<5)|0o12,(1<<5)|0o10]
    for i,word in enumerate(words):
        if (0,0,0,i) in archive:raise ValueError('Diagnostic overlaps archive')
        memory[0,0,0,i]=word
    memory[2,0o17,2,gate]=0
    memory[3,0o17,2,gate]=0
    write_tsv(path,memory)
    check=read_tsv(path)
    if any(check.get(k)!=v for k,v in archive.items()):raise ValueError('Archive modified')
    return dict(archived_words=len(archive),preserved_archived_words=len(archive),
                diagnostic_handshake_port_octal='173',sha256=hashlib.sha256(Path(path).read_bytes()).hexdigest())


def evaluate(frames,case):
    if len(frames)!=2 or [f['address'] for f in frames]!=[0o150,0o154]:
        raise ValueError('Expected exactly two AR100 result frames')
    values=[signed_word(frames[1]['value'])/128,signed_word(frames[0]['value'])/128]
    return dict(passed=values==case['expected_counts'],original_counts=values,frames=frames)


def run(runtime,output):
    runtime=Path(runtime);output=Path(output);output.mkdir(parents=True,exist_ok=False)
    image=runtime/'cf/AS512-runtime.tsv';before=hashlib.sha256(image.read_bytes()).hexdigest()
    report=dict(passed=False,full_navigation_validated=False,full_launch_validated=False)
    try:
        profile=output/'routine.tsv';report['profile']=write_stream_harness(profile)
        computer=Computer('AS512')
        if computer.lib.cpu_load(str(profile.with_suffix('')).encode()):raise ValueError('Native load failed')
        computer.command(dict(command='wire_enable'));expected=[]
        for i,case in enumerate(cases()):
            for port,value in ((0o127,case['current']),(0o117,case['previous']),(0o173,i+1)):
                if computer.lib.cpu_input(port,value):raise ValueError('Native input rejected')
            computer.advance(.02,ceil_boundary=True)
            r=evaluate(computer.command(dict(command='wire_drain'))['frames'],case)
            if not r['passed']:raise ValueError('Native routine mismatch')
            expected.append(r)
        with tempfile.TemporaryDirectory(prefix='apollo-accel-cfs-') as temp:
            destination=Path(temp)/'cpu1';shutil.copytree(runtime,destination)
            shutil.copyfile(profile,destination/'cf/AS512-runtime.tsv')
            with (output/'core.log').open('w') as log, ExitStack() as cleanup:
                isolation=DiagnosticIsolation();core=isolation.start(destination,log)
                cleanup.callback(stop_children,[core]);deadline=time.monotonic()+30
                while 'OPERATIONAL' not in (output/'core.log').read_text(errors='replace'):
                    if core.poll() is not None or time.monotonic()>deadline:raise RuntimeError('cFS startup failed')
                    time.sleep(.1)
                bridge=Bridge();cleanup.callback(bridge.close)
                bridge.wait(lambda:len(bridge.states)==4);check_barrier(bridge.states,0)
                bridge.command('LVDC','wire_enable');actual=[]
                for i,case in enumerate(cases()):
                    for port,value in ((0o127,case['current']),(0o117,case['previous']),(0o173,i+1)):
                        bridge.command('LVDC','input',port,value)
                    for name in ('LM','CM','AGS','LVDC'):bridge.command(name,'step',i+1,2)
                    check_barrier(bridge.states,i+1);frames=[]
                    for _ in range(3):
                        p=bridge.command('LVDC','wire_pop')
                        if not p['wire_available']:break
                        frames.append(dict(address=p['wire_address'],value=p['wire_value'],cycle=p['wire_cycle'],sequence=p['wire_sequence']))
                    actual.append(evaluate(frames,case))
                diagnostics=bridge.diagnostics()
                report.update(passed=actual==expected and diagnostics['commands_sent']==diagnostics['commands_confirmed']
                              and not diagnostics['recent_failures'],cases=len(actual),native=expected,cfs=actual,
                              diagnostics=diagnostics,isolation=isolation.evidence(core),final_computers=bridge.states)
    except Exception as error:report['error']=str(error)
    finally:
        report['source_image_unchanged']=before==hashlib.sha256(image.read_bytes()).hexdigest()
        report['passed'] &= report['source_image_unchanged']
        (output/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--runtime',required=True);p.add_argument('--output',required=True);a=p.parse_args()
    r=run(a.runtime,a.output);print(json.dumps(r,indent=2));raise SystemExit(0 if r['passed'] else 1)

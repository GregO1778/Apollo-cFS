"""Instruction-level LVDA held-source acceptance; no flight image is patched.

A modern diagnostic loop executes PIO032. It is stored only in previously
empty words beside the preserved archive and masks interrupt dispatch while
observing latches. Timer and physical delay-line qualification are separate.
"""
import argparse
import hashlib
import json
from pathlib import Path
from original.lvdc_image import read_tsv, write_tsv
from original_runtime import Computer, library_path
from saturn_sequence_acceptance import FOLDER

EXTERNAL_MASK = (1 << 24)-2


def write_harness(path):
    path=Path(path)
    if path.exists():raise ValueError('Use a new diagnostic image')
    archive=read_tsv(FOLDER/'LVDC-AS512.tsv');memory=dict(archive)
    # The diagnostic PIO173 supplies the reset mask; PIO032 is real hardware I/O.
    words=[(0o173<<5)|0o12,(0o32<<5)|0o12,0o10]
    for i,word in enumerate(words):
        if (0,0,0,i) in archive:raise ValueError('Diagnostic overlaps archive')
        memory[0,0,0,i]=word
    write_tsv(path,memory);written=read_tsv(path)
    if any(written.get(k)!=v for k,v in archive.items()):raise ValueError('Archive modified')
    return dict(preserved_archived_words=len(archive),diagnostic_words=len(words),
                sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def exercise(command,step,state):
    command('interrupt_enable',0,1)
    # Prevent diagnostic dispatch into the mission's interrupt service routine.
    command('input',0o72,(1<<25)-1)
    rows=[]
    def check(label,sources,limited,latches):
        actual=state()['interrupt_lines']
        expected=dict(enabled=True,sources=sources,limited=limited,latches=latches)
        got={**actual,'latches':actual['latches']&EXTERNAL_MASK}
        rows.append(dict(label=label,expected=expected,actual=got,passed=expected==got))
        if expected!=got:raise ValueError('Held-source mismatch: '+label)
    for bit in range(1,24):
        a=1<<bit;b=1<<(1 if bit==23 else bit+1)
        command('input',0o173,0)
        step() # settle the prior iteration's fetched reset mask
        command('interrupt_source',bit,1)
        check(f'{bit}/assert',a,0,a)
        step();check(f'{bit}/zero-ack',a,0,a)
        command('input',0o173,a>>1)
        step();check(f'{bit}/ack-held',a,a,0)
        command('interrupt_source',bit,1) # duplicate transport delivery is harmless
        step();check(f'{bit}/held-again',a,a,0)
        other=1 if bit==23 else bit+1
        command('interrupt_source',other,1)
        step();check(f'{bit}/independent-source',a|b,a,b)
        command('interrupt_source',bit,0)
        command('input',0o173,0)
        step() # let any already-fetched acknowledgement finish before a new edge
        check(f'{bit}/fall',b,0,b)
        command('interrupt_source',bit,1)
        check(f'{bit}/reassert',a|b,0,a|b)
        # A short source pulse must remain latched even after it falls.
        command('interrupt_source',bit,0)
        command('interrupt_source',other,0)
        step();check(f'{bit}/fallen-before-ack',0,0,a|b)
        command('input',0o173,(a|b)>>1)
        step();check(f'{bit}/clear',0,0,0)
    return rows


def native(profile):
    computer=Computer('AS512')
    if computer.lib.cpu_load(str(Path(profile).with_suffix('')).encode()):raise ValueError('Load failed')
    def command(action,address,value):
        if action=='input':computer.command(dict(command='input',channel=address,value=value))
        elif action=='interrupt_enable':computer.command(dict(command=action))
        else:computer.command(dict(command=action,bit=address,level=value))
    rows=exercise(command,lambda:computer.advance(.02,ceil_boundary=True),computer.status)
    return dict(passed=all(r['passed'] for r in rows),checks=rows,cycles=computer.status()['cycles'])


def run(output):
    output=Path(output)
    if output.exists():raise ValueError('Use new evidence path')
    output.parent.mkdir(parents=True,exist_ok=True)
    profile=output.with_suffix('.tsv');image=write_harness(profile)
    result=native(profile)
    result.update(profile=image,library_sha256=hashlib.sha256(library_path('lvdc').read_bytes()).hexdigest(),
                  scope='Functional external-source limiting through actual PIO032 instructions',
                  physical_delay_line_validated=False,full_launch_validated=False)
    output.write_text(json.dumps(result,indent=2)+'\n');return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',required=True);a=p.parse_args()
    r=run(a.output);print(json.dumps(dict(passed=r['passed'],checks=len(r['checks']))));raise SystemExit(not r['passed'])


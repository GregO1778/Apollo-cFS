"""Compare LVDA counter differences with the unmodified AS-512 AR100 routine.

This is isolated routine acceptance, NOT a launch or navigation acceptance.
The modern bootstrap calls original AR100 and exports its A/B results. It
does not patch the routine, its constants, or any archived initial word.
"""
import argparse
import hashlib
import json
from pathlib import Path
from original.lvdc_image import read_tsv, write_tsv
from original.telemetry import signed_word
from original_runtime import Computer, library_path
from saturn_sequence_acceptance import FOLDER
from lvda_accelerometers import pack, changes, QUANTUM_M_S


def write_harness(path):
    archive = read_tsv(FOLDER/'LVDC-AS512.tsv')
    memory = dict(archive)
    # HOP to the next bootstrap instruction with data module 2/sector 13.
    # PIO 127 receives current counters; PIO 117 receives previous counters
    # in this COMPONENT TEST only. The real axis ports are X/Y/Z=127/117/107.
    # STO VIA0; CLA old via PIO; original HOP AR100; export B and PQ(A); halt.
    words = [0o17740, (0o127<<5)|0o12, (0o40<<5)|0o33,
             (0o117<<5)|0o12, 0o12240, (0o150<<5)|0o12,
             0o17677, (0o154<<5)|0o12, (8<<5)|0o10]
    additions = {(0,0,0,i):word for i,word in enumerate(words)}
    additions[0,0,2,0o377] = (1<<7)|(2<<17)|(0o13<<20)
    for key in additions:
        if key in archive:
            raise ValueError('Diagnostic overlaps original archive')
    # Pin the original CALL operand, return extraction, masks and AR100 entry.
    checks = {(4,1,0,2):0o12240, (4,1,0,4):0o17677,
              (4,1,0,0o75):0o17773, (2,0o13,2,0o247):0x3ffc000,
              (2,0o13,2,0o250):0xfff}
    if any(memory.get(k)!=v for k,v in checks.items()):
        raise ValueError('Unrecognized original accelerometer routine')
    memory.update(additions)
    write_tsv(path,memory)
    written=read_tsv(path)
    if any(written.get(k)!=v for k,v in archive.items()):
        raise ValueError('Archive preservation failed')
    return dict(archived_words=len(archive), preserved_archived_words=len(archive),
                modern_diagnostic_words=len(additions),
                sha256=hashlib.sha256(Path(path).read_bytes()).hexdigest())


def cases():
    values=[]
    for start in (0,1,2047,2048,4094,4095):
        for delta in (-2047,-31,-1,0,1,31,2047):
            values.append(dict(previous=pack(start,4095-start),
                               current=pack((start+delta)&4095,(4095-start-delta)&4095),
                               expected_counts=[delta,-delta]))
    return values


def run(output):
    output=Path(output).resolve()
    profile=output.with_suffix('.tsv')
    if output.exists() or profile.exists():raise ValueError('Use a new evidence path')
    output.parent.mkdir(parents=True,exist_ok=True)
    app=Path(__file__).parent
    files=[Path(__file__),app/'lvda_accelerometers.py',app/'original/telemetry.py',
           app/'original/lvdc_host.c',library_path('lvdc'),FOLDER/'LVDC-AS512.tsv',
           FOLDER/'ACCELEROMETER_READ.lvdc',FOLDER/'GFP_DATA_PACK.lvdc']
    def identities():return {str(p.relative_to(app)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    before=identities();profile_info=write_harness(profile);computer=Computer('AS512');results=[]
    for case in cases():
        if computer.lib.cpu_load(str(profile.with_suffix('')).encode()):raise ValueError('Load failed')
        computer.command(dict(command='wire_enable'))
        for port,value in ((0o127,case['current']),(0o117,case['previous'])):
            if computer.lib.cpu_input(port,value):raise ValueError('Input rejected')
        if computer.lib.cpu_step(60):raise ValueError('Original routine failed')
        frames=computer.command(dict(command='wire_drain'))['frames']
        if len(frames)!=2 or [f['address'] for f in frames]!=[0o150,0o154]:
            raise ValueError('Missing original-routine results')
        # Original AR100 returns deltaB in ACC and deltaA in PQ, both B18:
        # one raw .05 m/s count is represented by 2**7 in the 26-bit word.
        original=[signed_word(frames[1]['value'])/128,signed_word(frames[0]['value'])/128]
        decoded=list(changes(case['previous'],case['current']))
        results.append(dict(**case,original_counts=original,decoded_counts=decoded,
                            delta_v_m_s=[x*QUANTUM_M_S for x in original],
                            passed=original==decoded==case['expected_counts'],frames=frames))
    unchanged=before==identities()
    report=dict(passed=unchanged and all(r['passed'] for r in results),cases=results,
                source_identity=before,source_unchanged_during_run=unchanged,
                profile=profile_info,full_navigation_validated=False,
                scope='Original AR100 component test; synthetic counter inputs, no vehicle flight')
    output.write_text(json.dumps(report,indent=2)+'\n')
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',required=True);a=p.parse_args()
    r=run(a.output);print(json.dumps(dict(passed=r['passed'],cases=len(r['cases']))));raise SystemExit(0 if r['passed'] else 1)

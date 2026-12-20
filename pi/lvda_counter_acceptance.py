"""Functional special-counter timing through real PIO and MPH instructions.
Synthetic diagnostic only; no AS-512 flight image is altered.
"""
from pathlib import Path
import hashlib,tempfile
from original.lvdc_image import write_tsv
from original_runtime import Computer
from lvda_resolvers import pack

def write_image(path):
    code=[(0o12,0o217),(0o5,0o100),(0o12,0o353),(0o12,0o50),
          (0o12,0o353),(0o12,0o54),(0o12,0o217),(0o17,0o100),
          (0o12,0o353),(0o12,0o60),(0o10,10)]
    memory={(0,0,0,i):op|(arg<<5) for i,(op,arg) in enumerate(code)}
    memory[0,0,2,0o100]=0;write_tsv(path,memory)
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def native():
    c=Computer('AS512')
    with tempfile.TemporaryDirectory() as d:
        base=Path(d)/'counter';digest=write_image(str(base)+'.tsv')
        if c.lib.cpu_load(str(base).encode()):raise ValueError('Counter diagnostic load failed')
        c.command(dict(command='wire_enable'));c.lib.cpu_input(0o353,pack(123,123))
        c.advance(.02,ceil_boundary=True)
        frames=c.command(dict(command='wire_drain'))['frames']
        expected=[(0o50,pack(869,869)),(0o54,pack(123,123)),(0o60,pack(174,174))]
        if [(f['address'],f['value']) for f in frames]!=expected:raise ValueError('Counter gate timing or normal sample failed')
        return dict(passed=True,diagnostic_sha256=digest,frames=frames,state=c.status())

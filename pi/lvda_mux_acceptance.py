"""Request-driven resolver fine/backup multiplexer through real PIO instructions.
Synthetic diagnostic only; no AS-512 flight image is altered.
"""
from pathlib import Path
import hashlib,tempfile
from original.lvdc_image import write_tsv
from original_runtime import Computer
from lvda_resolvers import pack

def write_image(path):
    code=[]
    for port,out in ((0o353,0o50),(0o363,0o54),(0o203,0o60),(0o353,0o64)):
        code.extend([(0o12,port),(0o12,out)]+[(0o17,0o370)]*30)
    for control,out in ((0o22,0o70),(0o26,0o74)):
        code.extend([(0o17,0o371),(0o12,control),(0o17,0o372),(0o12,0o76)]+[(0o17,0o370)]*30+[(0o12,0o363),(0o12,out)])
    code.append((0o10,len(code)))
    memory={(0,0,0,i):op|(arg<<5) for i,(op,arg) in enumerate(code)}
    memory[0,0,2,0o370]=0;memory[0,0,2,0o371]=8;memory[0,0,2,0o372]=1;write_tsv(path,memory)
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def native():
    c=Computer('AS512')
    with tempfile.TemporaryDirectory() as d:
        base=Path(d)/'counter';digest=write_image(str(base)+'.tsv')
        if c.lib.cpu_load(str(base).encode()):raise ValueError('Counter diagnostic load failed')
        c.command(dict(command='wire_enable'));c.command(dict(command='resolver_enable'));c.lib.cpu_input(0o72,(1<<25)-1)
        for bank in range(6):c.command(dict(command='resolver_sample',bank=bank,value=pack((bank+1)*100,(bank+1)*100)))
        c.advance(.02,ceil_boundary=True)
        frames=c.command(dict(command='wire_drain'))['frames']
        expected=[(port,pack(x,x)) for port,x in zip((0o50,0o54,0o60,0o64,0o70,0o74),(300,200,100,600,600,300))]
        if [(f['address'],f['value']) for f in frames if f['address'] in (0o50,0o54,0o60,0o64,0o70,0o74)]!=expected:raise ValueError('Counter gate timing or normal sample failed')
        return dict(passed=True,diagnostic_sha256=digest,frames=frames,state=c.status())

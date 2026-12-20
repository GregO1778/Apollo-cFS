"""Finalize durable spool chunks as segmented history without per-row disk rewrites."""
from pathlib import Path
import hashlib,json,uuid
from wire_spool import Inbox,publish
from mission_wire_history import Ledger,verify
from boundary_recording import checksum

def finalize(source,count,directory,expected,guard=None,limit=12*1024**3,segment=4194304):
    files=sorted(Path(source).glob('*.chunk'))
    if type(count)!=int or count<=0 or count!=len(files):raise ValueError('Incomplete spool')
    if not 1024<=segment<=limit:raise ValueError('Invalid budget')
    directory=Path(directory)
    directory.mkdir(parents=True,exist_ok=True)
    identifier=uuid.uuid4().hex
    parts=[]
    rows=size=0
    previous='0'*64
    ledger=None
    done=False
    for i,f in enumerate(files):
        if f.is_symlink() or f.stat().st_size>segment:raise ValueError('Bad source')
        data=f.read_bytes()
        Inbox.check(f.name,data,i)
        size+=len(data)
        if size>limit:raise ValueError('Budget exceeded')
        first=rows
        for line in data.splitlines():
            row=json.loads(line)
            sig=row.pop('sha256')
            if done or set(row)!={'index','kind','state','previous_sha256'} or row['index']!=rows or row['previous_sha256']!=previous or checksum(row)!=sig:
                raise ValueError('Invalid spool chain')
            if guard is not None:guard.observe(row)
            state=row['state']
            if rows==0 and row['kind']=='start':ledger=Ledger(state)
            elif ledger and row['kind']=='barrier':ledger.barrier(state)
            elif ledger and row['kind']=='end':
                ledger.finish(state)
                done=True
            else:raise ValueError('Unexpected row')
            rows+=1
            previous=sig
        name=identifier+f'.part{i:06d}.jsonl'
        publish(directory/name,data)
        digest=hashlib.sha256(data).hexdigest()
        if hashlib.sha256((directory/name).read_bytes()).hexdigest()!=digest:raise OSError('Copy mismatch')
        parts.append(dict(file=name,bytes=len(data),records=rows-first,first_index=first,sha256=digest))
    if not done or (guard is not None and not guard.matched):raise ValueError('Missing end or prefix')
    if dict(**ledger.status(),output_counts_reconciled=True)!=expected:raise ValueError('Independent engine summary mismatch')
    m=dict(format='apollo-boundary-segments-v1',id=identifier,complete=True,bytes=size,records=rows,last_sha256=previous,total_budget_bytes=limit,segment_budget_bytes=segment,parts=parts)
    path=directory/(identifier+'.segments.json')
    publish(path,json.dumps(m,indent=2).encode())
    return path,verify(path)

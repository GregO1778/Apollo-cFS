"""Durable bounded cFS boundary telemetry; not a whole-system checkpoint."""
import hashlib,json,os
from pathlib import Path
import uuid

def checksum(row):
    return hashlib.sha256(json.dumps(row,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()

class BoundaryRecording:
    def __init__(self,directory,initial,max_bytes=512*1024*1024):
        if type(max_bytes) is not int or max_bytes<1024:raise ValueError('Recording limit must be at least 1024 bytes')
        directory=Path(directory);directory.mkdir(parents=True,exist_ok=True)
        self.identifier=uuid.uuid4().hex;self.path=directory/(self.identifier+'.jsonl')
        self.limit=max_bytes;self.size=0;self.rows=0;self.last='0'*64;self.active=True;self.error=None
        self.stream=self.path.open('xb')
        try:self.append('start',initial)
        except Exception:self.stream.close();self.active=False;raise
    def append(self,kind,state):
        if not self.active:raise ValueError('Recording is closed')
        try:
            row=dict(index=self.rows,kind=kind,previous_sha256=self.last,state=state)
            digest=checksum(row);row['sha256']=digest
            data=(json.dumps(row,allow_nan=False)+'\n').encode()
            if self.size+len(data)>self.limit:raise OSError('Recording size limit reached; execution must pause')
            self.stream.write(data);self.stream.flush();os.fsync(self.stream.fileno())
        except Exception as exc:
            self.error=str(exc);self.active=False;self.stream.close();raise
        self.last=digest;self.rows+=1;self.size+=len(data)
    def finish(self,state):
        if self.active:
            try:self.append('end',state)
            finally:self.active=False;self.stream.close()
    def status(self):return dict(id=self.identifier,active=self.active,records=self.rows,bytes=self.size,error=self.error,complete=not self.active and self.error is None,restorable=False)

def verify(path):
    previous='0'*64;index=0;start=None;sequence=None;ended=False;barriers=0
    from segmented_recording import iter_lines
    for line in iter_lines(path):
        row=json.loads(line)
        if not isinstance(row,dict):raise ValueError('Invalid record')
        digest=row.pop('sha256',None)
        if row.get('index')!=index or row.get('previous_sha256')!=previous or checksum(row)!=digest:raise ValueError('Broken recording integrity')
        if ended:raise ValueError('Records after end')
        state=row['state'];kind=row['kind']
        if index==0:
            if kind!='start':raise ValueError('Missing start record')
            start=state;sequence=state['sequence']
        elif kind=='barrier':
            if state['session_id']!=start['session_id'] or state['sequence']!=sequence+1:raise ValueError('Missing or mismatched barrier')
            if not state.get('all_computers_paused'):raise ValueError('Unconfirmed barrier')
            sequence=state['sequence'];barriers+=1
        elif kind=='end':
            if state['session_id']!=start['session_id'] or state['sequence']!=sequence:raise ValueError('Mismatched final state')
            ended=True
        else:raise ValueError('Unexpected record kind')
        previous=digest;index+=1
    if not ended:raise ValueError('Incomplete recording')
    return dict(integrity_passed=True,barriers=barriers,first_sequence=start['sequence'],last_sequence=sequence,authenticated=False,full_mission_validated=False)

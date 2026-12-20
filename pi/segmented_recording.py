"""Bounded segments of one continuous boundary-recording hash chain.

A final manifest is published only after the end record and all segments are
fsynced. Segment hashes detect corruption, not malicious authenticated changes.
An absent final manifest means an incomplete recording; parts are retained.
"""
import hashlib,json,os,re,uuid
from pathlib import Path
from boundary_recording import checksum

class SegmentedRecording:
 def __init__(self,directory,initial,max_bytes,segment_bytes):
  if type(max_bytes) is not int or type(segment_bytes) is not int or not 1024<=segment_bytes<=max_bytes:raise ValueError('Explicit total and segment byte budgets required')
  directory=Path(directory);directory.mkdir(parents=True,exist_ok=True)
  self.identifier=uuid.uuid4().hex;self.path=directory/(self.identifier+'.segments.json')
  self.limit=max_bytes;self.segment_limit=segment_bytes;self.size=0;self.rows=0;self.last='0'*64;self.active=True;self.error=None;self.parts=[];self.segment_size=0;self.segment_rows=0;self.segment_first=0;self.stream=None
  self._open()
  try:self.append('start',initial)
  except Exception:self._fail();raise
 def _open(self):
  self.segment_path=self.path.parent/(self.identifier+f'.part{len(self.parts):06d}.jsonl')
  self.stream=self.segment_path.open('xb');self.segment_hash=hashlib.sha256();self.segment_size=0;self.segment_rows=0;self.segment_first=self.rows
 def _close(self):
  self.stream.flush();os.fsync(self.stream.fileno());self.stream.close()
  self.parts.append(dict(file=self.segment_path.name,bytes=self.segment_size,records=self.segment_rows,first_index=self.segment_first,sha256=self.segment_hash.hexdigest()))
 def _fail(self,error=None):
  if error is not None:self.error=str(error)
  self.active=False
  if self.stream is not None and not self.stream.closed:self.stream.close()
 def append(self,kind,state):
  if not self.active:raise ValueError('Recording is closed')
  try:
   row=dict(index=self.rows,kind=kind,previous_sha256=self.last,state=state);digest=checksum(row);row['sha256']=digest;data=(json.dumps(row,allow_nan=False)+'\n').encode()
   if len(data)>self.segment_limit:raise OSError('One barrier exceeds segment budget; execution must pause')
   if self.size+len(data)>self.limit:raise OSError('Total recording budget reached; execution must pause')
   if self.segment_size+len(data)>self.segment_limit:self._close();self._open()
   self.stream.write(data);self.stream.flush();os.fsync(self.stream.fileno())
   self.segment_hash.update(data);self.segment_size+=len(data);self.segment_rows+=1;self.size+=len(data);self.rows+=1;self.last=digest
  except Exception as e:self._fail(e);raise
 def finish(self,state):
  if not self.active:return
  try:
   self.append('end',state);self._close()
   manifest=dict(format='apollo-boundary-segments-v1',id=self.identifier,complete=True,bytes=self.size,records=self.rows,last_sha256=self.last,total_budget_bytes=self.limit,segment_budget_bytes=self.segment_limit,parts=self.parts)
   partial=self.path.with_name(self.path.name+'.partial')
   with partial.open('xb') as f:f.write((json.dumps(manifest,indent=2)+'\n').encode());f.flush();os.fsync(f.fileno())
   partial.rename(self.path);self.active=False
  except Exception as e:self._fail(e);raise
 def status(self):return dict(id=self.identifier,active=self.active,records=self.rows,bytes=self.size,error=self.error,complete=not self.active and self.error is None and self.path.exists(),restorable=False,format='apollo-boundary-segments-v1',segments=len(self.parts)+(int(self.segment_rows>0) if self.active else 0),segment_budget_bytes=self.segment_limit,total_budget_bytes=self.limit)

def manifest(path):
 path=Path(path)
 if path.stat().st_size>32*1024*1024:raise ValueError('Segment manifest is too large')
 d=json.loads(path.read_text(encoding='utf-8'))
 expected={'format','id','complete','bytes','records','last_sha256','total_budget_bytes','segment_budget_bytes','parts'}
 if not isinstance(d,dict) or set(d)!=expected or d['format']!='apollo-boundary-segments-v1' or d['complete'] is not True or not isinstance(d['id'],str) or not re.fullmatch('[0-9a-f]{32}',d['id']):raise ValueError('Complete segmented manifest required')
 for k in ('bytes','records','total_budget_bytes','segment_budget_bytes'):
  if type(d[k]) is not int or d[k]<=0:raise ValueError('Positive manifest integer required')
 if not 1024<=d['segment_budget_bytes']<=d['total_budget_bytes'] or d['bytes']>d['total_budget_bytes']:raise ValueError('Segment budgets exceeded')
 if not isinstance(d['last_sha256'],str) or not re.fullmatch('[0-9a-f]{64}',d['last_sha256']):raise ValueError('Final chain identity required')
 if not isinstance(d['parts'],list) or not 1<=len(d['parts'])<=100000:raise ValueError('Bounded nonempty segment list required')
 size=rows=0
 for i,p in enumerate(d['parts']):
  if not isinstance(p,dict) or set(p)!={'file','bytes','records','first_index','sha256'} or p['file']!=d['id']+f'.part{i:06d}.jsonl':raise ValueError('Ordered local segment filenames required')
  for k in ('bytes','records','first_index'):
   if type(p[k]) is not int or p[k]<0:raise ValueError('Segment integer required')
  if not 0<p['bytes']<=d['segment_budget_bytes'] or p['records']<1 or p['first_index']!=rows:raise ValueError('Segment range or budget mismatch')
  if not isinstance(p['sha256'],str) or not re.fullmatch('[0-9a-f]{64}',p['sha256']):raise ValueError('Segment hash required')
  target=path.parent/p['file']
  if target.is_symlink() or target.resolve().parent!=path.parent.resolve():raise ValueError('Segment must remain in recording directory')
  size+=p['bytes'];rows+=p['records']
 if (size,rows)!=(d['bytes'],d['records']):raise ValueError('Segment totals mismatch')
 return d

def iter_lines(path):
 """Read a legacy JSONL or verify every segment of a finalized manifest."""
 path=Path(path)
 if not path.name.endswith('.segments.json'):
  with path.open(encoding='utf-8') as f:yield from f
  return
 d=manifest(path);original=path.read_bytes();last=None
 for part in d['parts']:
  target=path.parent/part['file'];h=hashlib.sha256();count=size=0
  with target.open('rb') as f:
   for raw in f:
    size+=len(raw)
    if size>part['bytes'] or not raw.endswith(b'\n'):raise ValueError('Truncated or oversized segment')
    h.update(raw);count+=1;line=raw.decode('utf-8');last=line;yield line
  if size!=part['bytes'] or count!=part['records'] or h.hexdigest()!=part['sha256']:raise ValueError('Segment integrity mismatch')
 if json.loads(last).get('sha256')!=d['last_sha256']:raise ValueError('Final segment chain mismatch')
 if path.read_bytes()!=original:raise ValueError('Segment manifest changed during read')

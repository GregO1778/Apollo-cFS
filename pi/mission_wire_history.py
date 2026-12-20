"""Loss-detecting four-computer raw electrical history with exact clock ratios.

This records every output frame, not only the latest value of each port. Hash
chaining detects accidental changes; it is not cryptographic authentication.
A clean end requires independent engine output-write counts to reconcile.
"""
import copy,json,re
from fractions import Fraction
from pathlib import Path
from boundary_recording import BoundaryRecording,verify as verify_chain
CLOCKS={'CM':(12,1024000),'LM':(12,1024000),'AGS':(1,1024000),'LVDC':(168,2048000)}
PROGRAMS={'CM':'Artemis072','LM':'Luminary210','AGS':'FP8','LVDC':'AS512'}
def integer(x):return type(x) is int and x>=0
class Ledger:
 def __init__(self,header):
  if not isinstance(header,dict) or set(header)!={'session_id','sequence','format','sources','initial_cycles','initial_writes'} or type(header['sequence']) is not int or header['sequence']!=0 or header['format']!='apollo-wire-history-v1' or not isinstance(header['session_id'],str) or not header['session_id']:raise ValueError('Explicit pristine history manifest required')
  for name in ('sources','initial_cycles','initial_writes'):
   if not isinstance(header[name],dict) or set(header[name])!=set(CLOCKS):raise ValueError('All four computer origins required')
  for n,clock in CLOCKS.items():
   source=header['sources'][n]
   if not isinstance(source,dict) or set(source)!={'program','clock_seconds','image_sha256','engine_sha256','definitions_sha256'} or source['program']!=PROGRAMS[n] or source['clock_seconds']!=list(clock) or any(type(x) is not int for x in source['clock_seconds']):raise ValueError('Pinned original program and exact clock required')
   for k in ('image_sha256','engine_sha256','definitions_sha256'):
    if not isinstance(source[k],str) or not re.fullmatch('[0-9a-f]{64}',source[k]):raise ValueError('SHA256 source identity required')
   if header['initial_cycles'][n]!=0 or not integer(header['initial_cycles'][n]) or not integer(header['initial_writes'][n]):raise ValueError('Capture must start before execution')
  self.header=copy.deepcopy(header);self.sequence=0;self.cycles=dict(header['initial_cycles']);self.counts={n:0 for n in CLOCKS};self.last_cycle=dict(self.cycles)
 def barrier(self,row):
  if not isinstance(row,dict) or set(row)!={'session_id','sequence','all_computers_paused','cycles','frames','capture_drained'} or row['session_id']!=self.header['session_id'] or type(row['sequence']) is not int or row['sequence']!=self.sequence+1 or row['all_computers_paused'] is not True:raise ValueError('Confirmed consecutive history barrier required')
  for k in ('cycles','frames','capture_drained'):
   if not isinstance(row[k],dict) or set(row[k])!=set(CLOCKS):raise ValueError('Four complete stream boundaries required')
  counts=dict(self.counts);last=dict(self.last_cycle)
  for n in CLOCKS:
   end=row['cycles'][n]
   if not integer(end) or end<self.cycles[n] or row['capture_drained'][n] is not True or not isinstance(row['frames'][n],list):raise ValueError('Capture overflow, incomplete drain or reversed clock')
   for frame in row['frames'][n]:
    if not isinstance(frame,dict) or set(frame)!={'sequence','cycle','address','value'} or any(not integer(frame[k]) for k in frame):raise ValueError('Four integer raw frame fields required')
    if frame['sequence']!=counts[n]+1 or not max(self.cycles[n],last[n])<=frame['cycle']<=end:raise ValueError('Missing, duplicate, reversed or out-of-bound raw frame')
    # Keep full transport words, including documented pseudo-output channels.
    if frame['address']>=1024 or frame['value']>=1<<32:raise ValueError('Raw wire field outside adapter width')
    counts[n]+=1;last[n]=frame['cycle']
  self.counts=counts;self.last_cycle=last;self.cycles=dict(row['cycles']);self.sequence=row['sequence']
 def finish(self,row):
  if not isinstance(row,dict) or set(row)!={'session_id','sequence','cycles','output_writes'} or row['session_id']!=self.header['session_id'] or type(row['sequence']) is not int or row['sequence']!=self.sequence or row['cycles']!=self.cycles or any(not integer(x) for x in row['cycles'].values()) or not isinstance(row['output_writes'],dict) or set(row['output_writes'])!=set(CLOCKS):raise ValueError('Final engine boundary does not match recorded history')
  for n in CLOCKS:
   total=row['output_writes'][n]
   if not integer(total) or total-self.header['initial_writes'][n]!=self.counts[n]:raise ValueError('Engine output writes do not reconcile: '+n)
 def status(self):return dict(barriers=self.sequence,frames=dict(self.counts),cycles=dict(self.cycles),computer_seconds={n:dict(numerator=(f:=Fraction(self.cycles[n]*c[0],c[1])).numerator,denominator=f.denominator) for n,c in CLOCKS.items()})
class MissionWireHistory:
 def __init__(self,directory,header,max_bytes=512*1024*1024,*,segment_bytes=None):
  self.ledger=Ledger(header)
  if segment_bytes is None:self.record=BoundaryRecording(directory,header,max_bytes)
  else:
   from segmented_recording import SegmentedRecording
   self.record=SegmentedRecording(directory,header,max_bytes,segment_bytes)
  self.path=self.record.path
 def append(self,sequence,cycles,frames,capture_drained):
  row=dict(session_id=self.ledger.header['session_id'],sequence=sequence,all_computers_paused=True,cycles=cycles,frames=frames,capture_drained=capture_drained)
  candidate=copy.deepcopy(self.ledger);candidate.barrier(row);self.record.append('barrier',row);self.ledger=candidate
 def finish(self,output_writes):
  row=dict(session_id=self.ledger.header['session_id'],sequence=self.ledger.sequence,cycles=dict(self.ledger.cycles),output_writes=output_writes);self.ledger.finish(row);self.record.finish(row)
 def status(self):return dict(**self.record.status(),**self.ledger.status(),full_mission_validated=False)
def verify(path):
 chain=verify_chain(path);ledger=None
 from segmented_recording import iter_lines
 for line in iter_lines(path):
  r=json.loads(line)
  if r['kind']=='start':ledger=Ledger(r['state'])
  elif r['kind']=='barrier':ledger.barrier(r['state'])
  elif r['kind']=='end':ledger.finish(r['state'])
 return dict(**ledger.status(),integrity_passed=True,output_counts_reconciled=True,authenticated=False,full_mission_validated=False)

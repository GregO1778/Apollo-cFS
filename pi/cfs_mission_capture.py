"""Exclusive loss-detecting capture from four paused cFS original engines.

Optional AGC groups retain full adapter widths including pseudo channels.
AGS and LVDC still use individual pops. Never retry a pop: an uncertain reply may have consumed data.
"""
import copy,hashlib,json
from pathlib import Path
from mission_wire_history import MissionWireHistory,Ledger,CLOCKS,PROGRAMS,integer
from cfs_vehicle import check_barrier


def source_manifest(identity,definitions):
    files=identity.get('files',{}) if isinstance(identity,dict) else {}
    result={}
    for n,program in PROGRAMS.items():
        image=program+'.bin' if n!='LVDC' else 'AS512-runtime.tsv'
        try:result[n]=dict(program=program,clock_seconds=list(CLOCKS[n]),image_sha256=files['runtime/cf/'+image],engine_sha256=files['runtime/cf/orig_'+n.lower()+'.so'],definitions_sha256=definitions[n])
        except KeyError as e:raise ValueError('Identified original runtime and four definition identities required') from e
    return result


def definition_identities(root=None):
    root=Path(root or Path(__file__).parent)
    agc=hashlib.sha256((root/'references/agc-downlinks-v1/manifest.json').read_bytes()).hexdigest()
    return dict(CM=agc,LM=agc,AGS=hashlib.sha256((root/'original/programs/FP8/FP8.aea').read_bytes()).hexdigest(),LVDC=hashlib.sha256((root/'original/programs/AS512/GFP_DATA_PACK.lvdc').read_bytes()).hexdigest())


def drain(bridge,target):
    if target not in CLOCKS:raise ValueError('Unknown computer')
    frames=[]
    for _ in range(4097):
        packet=bridge.command(target,'wire_pop')
        if packet.get('paused')!=1 or packet.get('fault')!=0 or not integer(packet.get('cycles')):raise ValueError('Healthy paused capture required')
        available=packet.get('wire_available')
        if type(available) is not int or available not in (0,1):raise ValueError('Explicit capture availability required')
        if available==0:return frames
        row={k:packet.get('wire_'+k) for k in ('sequence','cycle','address','value')}
        if any(not integer(v) for v in row.values()) or row['address']>=1024 or row['value']>=1<<32 or row['cycle']>packet['cycles'] or row['sequence']<1:raise ValueError('Invalid raw capture frame')
        if frames and (row['sequence']!=frames[-1]['sequence']+1 or row['cycle']<frames[-1]['cycle']):raise ValueError('Lost or reversed raw capture')
        frames.append(row)
    raise ValueError('Capture did not drain within physical queue capacity')


def agc_groups(bridge,target):
    """Read bounded cFS operation 28 packets, preserving pseudo outputs."""
    if target not in ('CM','LM'):
        raise ValueError('AGC group transport required')
    frames=[]
    start=bridge.states[target]['cycles']
    for _ in range(513):
        packet=bridge.command(target,'wire_batch')
        if (packet.get('paused')!=1 or packet.get('fault')!=0 or packet.get('cycles')!=start):
            raise ValueError('Unstable AGC group boundary')
        state=packet['state']
        rows,empty=state.get('wire_batch'),state.get('wire_batch_empty')
        if (type(empty) is not bool or not isinstance(rows,list) or len(rows)>8
                or empty!=(len(rows)<8) or len(frames)+len(rows)>4096):
            raise ValueError('Incomplete or oversized AGC group')
        for row in rows:
            if not isinstance(row,list) or len(row)!=4 or not all(integer(x) and x>=0 for x in row):
                raise ValueError('Invalid AGC group fields')
            a,v,c,n=row
            if (a>=1024 or v>=1<<32 or c>start or n<1 or
                    (frames and (n!=frames[-1]['sequence']+1 or c<frames[-1]['cycle']))):
                raise ValueError('Invalid AGC group order or width')
            frames.append(dict(sequence=n,cycle=c,address=a,value=v))
        if empty:return frames
    raise ValueError('Missing AGC group termination')


class Capture:
    def __init__(self,bridge,directory,session_id,sources,max_bytes=512*1024*1024,*,segment_bytes=None,batch_agc=False,relay=None):
        if type(batch_agc) is not bool:raise ValueError("Explicit AGC transport flag required")
        self.batch_agc=batch_agc
        check_barrier(bridge.states,0)
        writes={n:bridge.states[n]['state'].get('output_writes') for n in CLOCKS}
        header=dict(session_id=session_id,sequence=0,format='apollo-wire-history-v1',sources=sources,initial_cycles={n:bridge.states[n]['cycles'] for n in CLOCKS},initial_writes=writes)
        Ledger(header) # Validate every origin before issuing any command.
        self.bridge=bridge
        if relay is None:
            self.history=MissionWireHistory(directory,header,max_bytes,segment_bytes=segment_bytes)
        else:
            from mission_wire_relay import Sender
            self.history=Sender(relay,header,max_bytes,segment_bytes=segment_bytes)
        self.enabled=[];self.error=None
        try:
            for n in CLOCKS:bridge.command(n,'wire_enable');self.enabled.append(n)
        except Exception as e:self.abort(e);raise
    @property
    def active(self):return self.history.record.active
    def abort(self,error):
        self.error=str(error);r=self.history.record
        r.error=self.error;r.active=False;r.stream.close()
    def barrier(self,sequence):
        if not self.active:raise ValueError('Capture is not active')
        try:
            check_barrier(self.bridge.states,sequence)
            cycles={n:self.bridge.states[n]['cycles'] for n in CLOCKS}
            frames={n:(agc_groups if self.batch_agc and n in ('CM','LM') else drain)(self.bridge,n) for n in CLOCKS}
            if any(self.bridge.states[n]['cycles']!=cycles[n] for n in CLOCKS):raise ValueError('Computer moved during capture')
            self.history.append(sequence,cycles,frames,{n:True for n in CLOCKS})
            # One queue owner. Return the same confirmed words to the plant
            # after the recorder accepts the barrier. Relay durability is verified at the receiver.
            return frames
        except Exception as e:self.abort(e);raise
    def finish(self):
        if not self.active:
            if self.error:raise ValueError('Incomplete raw capture: '+self.error)
            return
        try:
            check_barrier(self.bridge.states,self.history.ledger.sequence)
            # Inputs issued at the final paused boundary can emit outputs; those
            # require a subsequent complete barrier, never silently drop them.
            if any(drain(self.bridge,n) for n in CLOCKS):raise ValueError('Unrecorded final output: advance a complete capture barrier before finishing')
            self.history.finish({n:self.bridge.states[n]['state'].get('output_writes') for n in CLOCKS})
        except Exception as e:self.abort(e);raise
    def status(self):return dict(self.history.status(),capture_owner='exclusive cFS raw output',enabled=list(self.enabled))

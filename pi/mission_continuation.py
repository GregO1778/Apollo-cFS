"""Closed, resumable original-engine telemetry boundaries for the isolated cFS bench."""
from mission_wire_history import Ledger,CLOCKS
from mission_wire_extension import checked
from boundary_recording import checksum
from mission_decoder_state import freeze,thaw,fingerprint,Ags,Lvdc,Definitions,PROGRAMS
from agc_downlink_history import Framer
from cfs_mission_capture import drain
from cfs_vehicle import check_barrier


def record(i,kind,prev,state):
    row=dict(index=i,kind=kind,previous_sha256=prev,state=state)
    row['sha256']=checksum(row)
    return row


class MissionContinuation:
    def __init__(self,bridge,sources,stream,parent=None):
        self.bridge=bridge
        self.stream=stream
        self.sources=sources
        if parent is None:
            check_barrier(bridge.states,0)
            self.header=dict(session_id='coupled-bench',sequence=0,format='apollo-wire-history-v1',
                sources=sources,initial_cycles=self.cycles(),initial_writes=self.writes())
            self.ledger=Ledger(self.header)
            self.decoders={n:Framer(Definitions(p)) for n,p in PROGRAMS.items()}
            self.decoders.update(AGS=Ags(),LVDC=Lvdc())
            self.emit(record(0,'start','0'*64,self.header))
            for n in CLOCKS:bridge.command(n,'wire_enable')
        else:
            self.header=parent['header']
            if self.header['sources']!=sources:
                raise ValueError('Changed mission sources')
            self.ledger=l=Ledger(self.header)
            end=parent['end']
            checked(end)
            s=end['state']
            l.sequence=s['sequence']
            check_barrier(bridge.states,l.sequence)
            if end['index']!=l.sequence+1 or s['cycles']!=self.cycles() or s['output_writes']!=self.writes():
                raise ValueError('Engine and decoder boundaries differ')
            l.cycles=self.cycles()
            l.last_cycle=dict(l.cycles)
            l.counts={n:self.writes()[n]-self.header['initial_writes'][n] for n in CLOCKS}
            l.finish(s)
            self.previous=end['previous_sha256']
            self.decoders=thaw(parent['fleet'],parent['pin'],end)

    def cycles(self):
        return {n:self.bridge.states[n]['cycles'] for n in CLOCKS}

    def writes(self):
        return {n:self.bridge.states[n]['state']['output_writes'] for n in CLOCKS}

    def emit(self,row):
        import json
        self.stream.write(json.dumps(row,allow_nan=False)+'\n')
        self.previous=row['sha256']

    def barrier(self,i):
        check_barrier(self.bridge.states,i)
        clocks=self.cycles()
        frames={n:drain(self.bridge,n) for n in CLOCKS}
        if clocks!=self.cycles():
            raise ValueError('Unstable clock during drain')
        state=dict(session_id=self.header['session_id'],sequence=i,cycles=clocks,
                   frames=frames,all_computers_paused=True,capture_drained=dict.fromkeys(CLOCKS,True))
        self.ledger.barrier(state)
        for n in CLOCKS:
            for f in frames[n]:self.decoders[n].consume(f)
        self.emit(record(i,'barrier',self.previous,state))
        return frames

    def boundary(self):
        i=self.ledger.sequence
        check_barrier(self.bridge.states,i)
        s=dict(session_id=self.header['session_id'],sequence=i,cycles=self.cycles(),output_writes=self.writes())
        self.ledger.finish(s)
        end=record(i+1,'end',self.previous,s)
        fleet=freeze(self.decoders,end)
        self.stream.flush()
        return dict(header=self.header,end=end,fleet=fleet,pin=fingerprint(fleet))

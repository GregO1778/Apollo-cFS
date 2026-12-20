"""Independent streaming reconstruction from validated four-computer raw history."""
import argparse,hashlib,json,os
from fractions import Fraction
from agc_reviewed_units import interpret
from fp8_history_values import Engineering
from mission_event_index import EventIndex
from pathlib import Path
from mission_wire_history import verify,CLOCKS
from agc_downlink_history import Definitions,Framer
from ags_downlink_history import Decoder as AgsDecoder
from lvdc_downlink_history import Decoder as LvdcDecoder
from segmented_recording import iter_lines


def digest(path):
    with Path(path).open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()

def reconstruct(history,output,max_bytes=512*1024*1024):
    history=Path(history);output=Path(output)
    if type(max_bytes) is not int or max_bytes<1024:raise ValueError('Explicit output size budget required')
    source_hash=digest(history);integrity=verify(history)
    decoders={'CM':Framer(Definitions('Artemis072')),'LM':Framer(Definitions('Luminary210')),'AGS':AgsDecoder(),'LVDC':LvdcDecoder()}
    index=EventIndex()
    engineering=Engineering(decoders['AGS'])
    identities={n:d.definitions.identity if n in ('CM','LM') else d.identity for n,d in decoders.items()}
    temporary=output.with_name(output.name+'.partial');summary_path=output.with_name(output.name+'.summary.json')
    if output.exists() or temporary.exists() or summary_path.exists():raise ValueError('New reconstruction output path required')
    source=iter_lines(history)
    try:header=json.loads(next(source))['state']
    finally:source.close()
    if any(header['sources'][n]['definitions_sha256']!=identities[n] for n in CLOCKS):raise ValueError('Recorded definitions do not match independent decoder sources')
    output.parent.mkdir(parents=True,exist_ok=True);written=0;counts=dict.fromkeys(CLOCKS,0);events=dict.fromkeys(CLOCKS,0);unresolved=0;unknown_units=0
    with temporary.open('xb') as target:
        for line in iter_lines(history):
            row=json.loads(line)
            if row['kind']!='barrier':continue
            for n,d in decoders.items():
                for frame in row['state']['frames'][n]:
                    counts[n]+=1;event=d.consume(frame)
                    if event is None:continue
                    if n=='AGS':engineering.enrich(event)
                    if n in ('CM','LM'):event['reviewed_fields']=list(interpret(event))
                    changes=index.consume(n,event,frame,row['state']['sequence'])
                    if changes:event['wire_observations']=changes
                    events[n]+=1;clock=Fraction(frame['cycle']*CLOCKS[n][0],CLOCKS[n][1])
                    if n in ('CM','LM'):unresolved+=event['unresolved_values'];unknown_units+=event['unspecified_units']
                    elif event.get('physical_units_known') is False:unknown_units+=1
                    event=dict(computer=n,barrier=row['state']['sequence'],computer_seconds=dict(numerator=clock.numerator,denominator=clock.denominator),event=event)
                    data=(json.dumps(event,allow_nan=False,separators=(',',':'))+'\n').encode()
                    if written+len(data)>max_bytes:raise OSError('Reconstruction budget exceeded; partial output is not accepted')
                    target.write(data);written+=len(data)
        target.flush();os.fsync(target.fileno())
    if counts!=integrity['frames']:raise ValueError('Independent reconstruction frame counts differ')
    if digest(history)!=source_hash:raise ValueError('Raw history changed during independent reconstruction')
    statuses={n:d.status() for n,d in decoders.items()}
    indexed=index.report(statuses)
    if sum(indexed['event_counts'].values())!=sum(events.values()):
        raise ValueError('Event ledger mismatch')
    summary=dict(event_index=indexed,fp8_engineering=engineering.report(),integrity=integrity,raw_frames=counts,decoded_events=events,decoders=statuses,unresolved_values=unresolved,unspecified_physical_units=unknown_units,definitions_sha256=identities,history_sha256=source_hash,decoded_sha256=digest(temporary),full_mission_validated=False,physical_decode_complete=False,limitation='Original definitions retain unknown physical units and ambiguous phase scales; raw event reconstruction is not calibrated full-mission interpretation')
    # Publish only after the entire raw stream has reconciled. Incomplete partial
    # files remain explicit diagnostic evidence and cannot masquerade as output.
    temporary.rename(output)
    with summary_path.open('x',encoding='utf-8') as f:json.dump(summary,f,indent=2);f.write('\n')
    return summary

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('history',type=Path);p.add_argument('output',type=Path);a=p.parse_args();print(json.dumps(reconstruct(a.history,a.output),indent=2))

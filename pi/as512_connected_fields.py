"""Join independently matched AS512 interrupted PIOs to table and scalar data."""
import hashlib
from collections import Counter
from original.telemetry import SOURCE,definitions,signed_word
from lvda_accelerometers import unpack
from as512_counter_axes import attribution, verify
from lvdc_downlink_history import Decoder,TABLE_CHANNELS

def sources():
    text=SOURCE.with_name('NAVIGATION_EXTRAPOLATION.lvdc').read_bytes()
    if hashlib.sha256(text).hexdigest()!='0bfb7f4f924c6a453b34b72b991ae8729006be7795a7ef91ae97062c53241fc4':
        raise ValueError('Extrapolation source changed')
    lines=[line.split()[:3] for line in text.decode().splitlines()]
    for a in 'XYZ':
        if ['V.'+a+'S','SYN','D.V'+a+'S'] not in lines:raise ValueError('Unknown position alias')
    if 'D.KONS OCT     777777776' not in SOURCE.read_text():raise ValueError('Unknown end constant')

def scalar(event,marker):
    name=event['sender_field']
    f=event['frame']
    v=f['value']
    rows=[x for x in definitions().get((event['sender_mode']<<9)|f['address'],[]) if x['name']==name]
    if len(rows)!=1:raise ValueError('Undefined sender')
    d=rows[0]
    base=dict(field=name,raw=v,line=d['source_line'],sequence=f['sequence'],cycle=f['cycle'])
    # OG20 rotates D.VXS..D.VZS into V.TLX4..V.TLZ4 without changing
    # position units. Restrict to this listing site and pre-rescale path.
    if name=='V.TLZ4' and event['listing_line']==37283 and marker and f['sequence']<marker:
        from as512_interrupted_transmissions import listing
        lines=listing()
        if (d['scales']!=[23,27] or 'CLA,D.VAP1,MPY,D.VXS' not in lines[6387]
            or 'STO,V.TLX4' not in lines[6394] or 'U.MM00,L.VEC1,L.VECD' not in lines[37266]):
            raise ValueError('Missing OG20 position provenance')
        return dict(base,kind='position',scale=23,metres=signed_word(v)*.25,basis='OG20 pre-rescale rotation')
    if name in ('V.XS','V.YS','V.ZS'):
        if d['scales']!=[23,27] or marker is None:raise ValueError('Ambiguous position')
        scale=23 if f['sequence']<marker else 27
        return dict(base,kind='position',scale=scale,metres=signed_word(v)*2.**(scale-25))
    if event['scale'] is not None:
        if event['scale'] not in d['scales']:raise ValueError('Invalid scale')
        return dict(base,kind='scaled',value=event['value'],units=d['units'])
    if d['units']=='.05 M/SEC':
        return dict(base,**(attribution(name,d['source_line']) or {}),kind='counter_pair',counts=list(unpack(v)),quantum_m_s=.05,absolute_velocity=False)
    if d['units']=='RTC PULSES':
        return dict(base,kind='rtc',pulses=signed_word(v))
    if d['scales']:
        return dict(base,kind='phase_unresolved',choices=d['scales'],units=d['units'])
    return dict(base,kind='discrete',description=d['description'].strip())

def audit(frames,matched):
    sources()
    pending={e['frame']['sequence']:e for e in matched['events']}
    if len(pending)!=len(matched['events']):raise ValueError('Duplicate evidence')
    dec=Decoder()
    tables={i:[] for i in range(1,5)}
    ends=[]
    fields=[]
    for f in frames:
        result=dec.consume(f)
        if result['kind']=='interrupted_output':
            event=pending.pop(f['sequence'])
            if event['frame']!=f or result['mode']!=event['receiver_mode']:raise ValueError('Wrong instruction trace')
            if 'table' not in event:
                fields.append(scalar(event,matched['marker']))
                continue
            result=TABLE_CHANNELS[f['address']]
            if result['table']!=event['table'] or event['sender_mode']!=3:raise ValueError('Wrong table')
        elif result['kind'] not in ('table_end','table_word'):continue
        num=result['table']
        buf=tables[num]
        if result['end_marker']:
            if not buf or f['value']!=0o777777776>>1:raise ValueError('Empty table or bad terminator')
            ends.append(dict(table=num,first=buf[0],last=buf[-1],end=f['sequence'],words=len(buf),
                             remainder=len(buf)%result['entry_words']))
            buf.clear()
        else:buf.append(f['sequence'])
    if pending or dec.marker!=matched['marker'] or dec.sequence!=matched['frames']:raise ValueError('Missing transmissions')
    return dict(ends=ends,partial={k:len(v) for k,v in tables.items()},fields=fields,
                classes=dict(Counter(x['kind'] for x in fields)),axis_assignment_verified=verify(fields))

def entry(table,words):
    """Decode a complete source-ordered AS512 entry. Preserve the compressed clock code."""
    if table not in (1,3,4) or any(type(v)!=int or not 0<=v<1<<26 for v in words):
        raise ValueError('Unsupported table or word')
    if len(words)!={1:8,3:4,4:2}[table]:raise ValueError('Incomplete entry')
    stamp=words[0]&65535
    if table==1:
        if ([v>>23 for v in words]!=list(range(8)) or words[0]>>16!=1 or
            words[4]>>16!=0o1002 or words[4]&65535!=stamp):
            raise ValueError('Gimbal tag or clock mismatch')
        def channels(v):
            return dict(a=v>>11&2047,b=v&2047,disagreement=bool(v&1<<22))
        return dict(time_code=stamp,**{mode:{axis:channels(words[i+j]) for j,axis in enumerate('ZXY')}
                    for mode,i in [('fine',1),('backup',5)]})
    if table==3:
        if [v>>24 for v in words]!=[0,1,2,3] or words[0]>>16!=3:
            raise ValueError('Accelerometer tag mismatch')
        return dict(time_code=stamp,counts={axis:[v>>12&4095,v&4095] for axis,v in zip('ZXY',words[1:])},
                    quantum_m_s=.05)
    tag=words[0]>>16
    if tag not in (0o1013,0o11) or words[1]>>23!={0o1013:5,0o11:1}[tag]:
        raise ValueError('Miscellaneous tag mismatch')
    return dict(time_code=stamp,kind='switch_selector' if tag==0o1013 else 'discrete',payload=words[1]&0x7fffff)

def compressed(rows):
    path=SOURCE.with_name('DATA_COMPRESSION_ROUTINES.lvdc')
    if hashlib.sha256(path.read_bytes()).hexdigest()!='b3230524c7a37e9bae56235f0f5a2d18a7a830d401bdb056b122cdbc441b47fc':
        raise ValueError('Compression source changed')
    from as512_interrupted_transmissions import listing
    lines=listing()
    if any(text not in lines[n-1] for n,text in [(35737,'=O4054'),(35746,'V.SNA'),(35747,'SHR     3'),(35750,'=O5')]):
        raise ValueError('Changed selector packing')
    pending={i:[] for i in (1,3,4)}
    active=set()
    ends=Counter()
    entries=[]
    last=cycle=0
    for seq,tick,channel,value in rows:
        if seq<=last or tick<cycle:raise ValueError('Reversed table stream')
        last,cycle=seq,tick
        spec=TABLE_CHANNELS[channel]
        i=spec['table']
        if i not in pending:raise ValueError('EMR table has no reviewed layout')
        buf=pending[i]
        if spec['end_marker']:
            if buf or i not in active or value!=0x3ffffff:raise ValueError('Invalid end of table')
            ends[i]+=1
            active.remove(i)
            continue
        active.add(i)
        buf.append((seq,value))
        if len(buf)==spec['entry_words']:
            row=entry(i,[v for _,v in buf])
            entries.append(dict(table=i,pass_index=ends[i],sequences=[n for n,_ in buf],end_cycle=tick,**row))
            buf.clear()
    return dict(entries=entries,completed_tables=dict(ends),open_tables=sorted(active),partial_entries=pending)

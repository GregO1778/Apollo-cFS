"""Continuation of the four wire decoders, including lifetime accounting."""
import copy,hashlib,json
from agc_decoder_checkpoint import save,restore
from agc_downlink_history import Definitions
from ags_downlink_history import Decoder as Ags
from lvdc_downlink_history import Decoder as Lvdc
from mission_wire_extension import checked

PROGRAMS={'CM':'Artemis072','LM':'Luminary210'}
FIELDS={'AGS':'sequence cycle pending last_discretes completed orphans overwritten_ids unknown',
        'LVDC':'sequence cycle mode marker fresh table_words table_ends named raw hardware'}


def fingerprint(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True,allow_nan=False,separators=(',',':')).encode()).hexdigest()


def freeze(decoders,end):
    chain=checked(end)
    if end['kind']!='end' or set(decoders)!=set(PROGRAMS)|set(FIELDS):
        raise ValueError('Complete closed recording required')
    state={}
    for name,d in decoders.items():
        if d.cycle>end['state']['cycles'][name] or d.sequence!=end['state']['output_writes'][name]:
            raise ValueError('Decoder and wire boundary differ')
        if name in PROGRAMS:
            state[name]=list(save(d,chain))
        else:
            state[name]={k:copy.deepcopy(getattr(d,k)) for k in FIELDS[name].split()}
    return dict(version=1,chain=chain,state=state,ags=decoders['AGS'].identity,
                lvdc=decoders['LVDC'].identity,hardware=decoders['LVDC'].hardware_sources)


def thaw(data,pin,end):
    if fingerprint(data)!=pin or data['chain']!=checked(end):
        raise ValueError('Wrong checkpoint or history')
    decoders={k:restore(Definitions(program),*data['state'][k],data['chain']) for k,program in PROGRAMS.items()}
    decoders.update(AGS=Ags(),LVDC=Lvdc())
    for k,fields in FIELDS.items():
        for field in fields.split():
            setattr(decoders[k],field,copy.deepcopy(data['state'][k][field]))
    if freeze(decoders,end)!=data:
        raise ValueError('Decoder definitions or state mismatch')
    return decoders

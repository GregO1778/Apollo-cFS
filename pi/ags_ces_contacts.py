"""Shared CES contacts into FP8 discrete input word 1.

FP8 HARDWIRED 40 MS / IR4 / IR2 identifies active-low bit positions.
LM AOH 2.1 describes PGNS/manual followup. AGS MODE CONTROL remains a
separate explicitly configured switch, never inferred from PGNS MODE CONTROL.
"""
CONTACT_MASKS={'followup':0o40000,'auto':0o20000,'dps_on':0o10000,'aps_on':0o4000,'abort':0o2000,'abort_stage':0o1000}

def validate_faults(faults):
    if faults is None:return
    if not isinstance(faults,dict) or set(faults)-set(CONTACT_MASKS) or any(value not in ('stuck_asserted','stuck_deasserted') for value in faults.values()):raise ValueError('Known CES feedback contact faults required')

def feedback(prior,lm,engine_on,ascent,mode='attitude_hold',faults=None):
    # Estimated receiving-contact faults only; never change physical truth.
    validate_faults(faults)
    if type(prior) is not int or not 0<=prior<=0o777777 or type(engine_on) is not bool or type(ascent) is not bool:raise ValueError('Explicit AGS word and physical engine state required')
    if mode not in ('attitude_hold','auto'):raise ValueError('Explicit AGS mode switch required')
    for key in ('channel30','input31'):
        if type(lm.get(key)) is not int or not 0<=lm[key]<=0o77777:raise ValueError('Fresh shared crew contacts required')
    ch=lm['channel30'];manual=mode=='attitude_hold' and not lm['input31']&0o40000
    asserted={0o40000:not bool(ch&0o1000) or manual,0o20000:mode=='auto',
              0o10000:engine_on and not ascent,0o4000:engine_on and ascent,
              0o2000:not bool(ch&1),0o1000:not bool(ch&0o10)}
    word=prior
    for mask,on in asserted.items():word=(word&~mask) if on else (word|mask)
    for name,value in (faults or {}).items():
        mask=CONTACT_MASKS[name]
        word=word&~mask if value=='stuck_asserted' else word|mask
    return word

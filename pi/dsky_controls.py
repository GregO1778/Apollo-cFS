"""Original AGC DSKY inputs; simulation-time key pulses, not physical debounce."""
from p27_inputs import KEYS

KEY_NAMES=tuple(KEYS)+('PRO',)
HOLD_TICKS=10
RELEASE_TICKS=5

def key_events(computer,key):
    if computer not in ('LM','CM'):
        raise ValueError('DSKY requires LM or CM')
    if not isinstance(key,str) or key not in KEY_NAMES:
        raise ValueError('Unknown DSKY key')
    if key=='PRO':
        # AGC channel 032 bit 14 (one-based) is active low. Preserve other bits.
        action,address,pressed,released='input_bit',(13<<9)|0o32,0,1
    else:
        action,address,pressed,released='input',0o15,KEYS[key],0
    return tuple(dict(computer=computer,action=action,address=address,value=v)
                 for v in (pressed,released))

def hold_ticks(key,seconds=None):
    """An explicit PRO hold; other DSKY keys retain their qualified pulse."""
    from procedure_schedule import tick
    if seconds is None:
        return HOLD_TICKS
    if key != 'PRO':
        raise ValueError('Explicit hold duration is supported only for PRO')
    count=tick(seconds)
    if not 1 <= count <= 500:
        raise ValueError('PRO hold must be 0.02 to 10 simulation seconds')
    return count

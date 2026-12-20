"""Luminary permanent-vector units; INTEGRATION_INITIALIZATION.agc section 3.

Canonical double precision follows yaYUL Parse2DEC: two 14-bit magnitudes,
with both 15-bit words complemented for negative values. No frame conversion.
"""
from fractions import Fraction
import math


def number(value):
    if type(value) not in (int,float) or not math.isfinite(value):
        raise ValueError('Finite numeric physical quantity required')
    return Fraction(str(value))


def encode(value, full_scale):
    if isinstance(full_scale,bool) or not isinstance(full_scale,(int,float,Fraction)) or not math.isfinite(full_scale) or full_scale<=0:
        raise ValueError('Positive finite full scale required')
    x=number(value)/Fraction(str(full_scale))
    if abs(x)>=1:raise ValueError('Physical value exceeds AGC double-precision range')
    magnitude=abs(x)*(1<<28)
    raw=min((1<<28)-1,(magnitude+Fraction(1,2)).numerator//(magnitude+Fraction(1,2)).denominator)
    words=[raw>>14,raw&0o37777]
    return [w^0o77777 for w in words] if x<0 else words


def decode(words, full_scale):
    if len(words)!=2 or any(type(w)!=int or not 0<=w<=0o77777 for w in words):
        raise ValueError('Two 15-bit words required')
    # Decode canonical sign-agreeing pairs, including negative zero.
    negative=bool(words[0]&0o40000)
    if bool(words[1]&0o40000)!=negative:raise ValueError('Noncanonical mixed-sign double precision')
    a,b=[w^0o77777 for w in words] if negative else words
    return float(Fraction((a<<14)|b,1<<28)*full_scale*(-1 if negative else 1))


def decode_arithmetic(words, full_scale):
    """Read an AGC arithmetic pair, including mixed signs and either zero.

    Consistent with yaAGC SpToDecent: each one's-complement SP word has
    a signed magnitude; the high word has weight 2^14 relative to the low.
    Keep decode() strict for canonical external load validation.
    """
    if len(words)!=2 or any(type(w)!=int or not 0<=w<=0o77777 for w in words):
        raise ValueError('Two 15-bit words required')
    if number(full_scale)<=0:raise ValueError('Positive finite full scale required')
    def signed(word):return -(word^0o77777) if word&0o40000 else word
    return float(Fraction((signed(words[0])<<14)+signed(words[1]),1<<28)*number(full_scale))


def state_words(position_m, velocity_m_s, epoch_seconds, sphere='moon'):
    if sphere not in ('moon','earth'):raise ValueError('Choose moon or earth sphere')
    if not isinstance(position_m,list) or not isinstance(velocity_m_s,list) or len(position_m)!=3 or len(velocity_m_s)!=3:
        raise ValueError('Three position and three velocity components required')
    scales=[2**(27 if sphere=='moon' else 29)]*3+[100*2**(5 if sphere=='moon' else 7)]*3+[Fraction(1<<28,100)]
    values=position_m+velocity_m_s+[epoch_seconds]
    pairs=[encode(v,s) for v,s in zip(values,scales)]
    return dict(words=[w for pair in pairs for w in pair],
        decoded_values=[decode(p,s) for p,s in zip(pairs,scales)],
        quantization_steps=[float(Fraction(s,1<<28)) for s in scales],
        units=['m']*3+['m/s']*3+['s since AGC clock zero'],sphere=sphere,
        frame='AGC reference inertial axes; caller must transform coordinates',
        mission_values_validated=False)


if __name__=='__main__':
    import argparse,hashlib,json
    from pathlib import Path
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('input',type=Path);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--cfs-procedure',action='store_true')
    p.add_argument('--vehicle',choices=('LM','CSM'),default='LM',help='Vector stored inside Luminary, not a separate CM computer load')
    args=p.parse_args()
    raw=args.input.read_bytes();config=json.loads(raw)
    required={'position_m','velocity_m_s','epoch_seconds','sphere','reference_frame','provenance'}
    if not isinstance(config,dict) or set(config)!=required or config['reference_frame']!='agc_reference_inertial':
        p.error('Exact physical-vector schema and agc_reference_inertial frame required')
    if not isinstance(config['provenance'],str) or not config['provenance'].strip():
        p.error('Input provenance is required')
    try:r=state_words(config['position_m'],config['velocity_m_s'],config['epoch_seconds'],config['sphere'])
    except ValueError as exc:p.error(str(exc))
    r.update(input_sha256=hashlib.sha256(raw).hexdigest(),input=config,
             octal_words=[format(w,'05o') for w in r['words']])
    if args.cfs_procedure:
        from p27_inputs import physical_procedure
        from procedure_schedule import validate
        procedure=physical_procedure(r,args.vehicle);validate(procedure)
        data=json.dumps(procedure,indent=2)+'\n'
        r.update(procedure_sha256=hashlib.sha256(data.encode()).hexdigest(),vehicle=args.vehicle)
        args.output.with_suffix('.provenance.json').write_text(json.dumps(r,indent=2)+'\n')
        # Preserve the exact bytes hashed above on Windows as well as Linux.
        args.output.write_bytes(data.encode('utf-8'))
        print('cFS key procedure and encoding provenance exported; mission validity unestablished')
    else:
        args.output.write_text(json.dumps(r,indent=2)+'\n')
        print('Encoded 14 words; mission values and frame transformation remain unvalidated')

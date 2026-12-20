"""Explicit instantaneous state-frame and uniform-time conversion.

No astronomical orientation, ephemeris or leap-second values are inferred.
R maps source axes into AGC reference inertial axes. Omega is the angular
velocity of those source axes relative to AGC axes, expressed in AGC axes.
Origin position/velocity describe the source origin relative to the selected
central body, in AGC axes. Input velocity is the coordinate derivative in the
source frame, so v_agc = origin_velocity + R*v_source + omega cross R*r_source.
"""
from decimal import Decimal, InvalidOperation, localcontext
import math


def vector(value, label):
    if not isinstance(value,list) or len(value)!=3 or any(
        type(x) not in (int,float) or not math.isfinite(x) for x in value):
        raise ValueError(label+' must contain three finite numbers')
    return list(value)


def rotation(matrix):
    if not isinstance(matrix,list) or len(matrix)!=3:
        raise ValueError('A three-by-three rotation is required')
    rows=[vector(row,'Rotation row') for row in matrix]
    for i in range(3):
        for j in range(3):
            if abs(sum(rows[i][k]*rows[j][k] for k in range(3))-(i==j))>1e-8:
                raise ValueError('Rotation must be orthonormal')
    a,b,c=rows
    determinant=a[0]*(b[1]*c[2]-b[2]*c[1])-a[1]*(b[0]*c[2]-b[2]*c[0])+a[2]*(b[0]*c[1]-b[1]*c[0])
    if abs(determinant-1)>1e-8:raise ValueError('Rotation must have determinant +1')
    return rows


def epoch_seconds(sample, clock_zero):
    """Subtract split Julian dates in one explicitly supplied uniform time scale.

    Decimal second strings avoid cancellation of small intervals beside a large
    Julian date. UTC is rejected: a civil day cannot universally be 86400 s.
    """
    def read(value):
        if not isinstance(value,dict) or set(value)!={'day','seconds','scale'}:
            raise ValueError('Epoch requires day, seconds and scale')
        if type(value['day'])!=int or not 0<=value['day']<=10000000:
            raise ValueError('Julian day must be a bounded integer')
        if value['scale'] not in ('TAI','TT'):
            raise ValueError('Use an explicit uniform TAI or TT epoch; UTC/TDB conversion is not implicit')
        if not isinstance(value['seconds'],str):raise ValueError('Epoch seconds must be a decimal string')
        try:seconds=Decimal(value['seconds'])
        except InvalidOperation as exc:raise ValueError('Invalid epoch seconds') from exc
        if not seconds.is_finite() or not 0<=seconds<86400:
            raise ValueError('Epoch seconds must be in [0,86400)')
        return value['day'],seconds,value['scale']
    day,seconds,scale=read(sample);zero_day,zero_seconds,zero_scale=read(clock_zero)
    if scale!=zero_scale:raise ValueError('Epoch and AGC clock zero must use the same time scale')
    with localcontext() as context:
        context.prec=50
        return float(Decimal(day-zero_day)*86400+seconds-zero_seconds)


def transform_state(source):
    required={'position_m','velocity_m_s','epoch','clock_zero','sphere','transform'}
    if not isinstance(source,dict) or set(source)!=required:
        raise ValueError('Transformed state has missing or unexpected fields')
    if source['sphere'] not in ('earth','moon'):raise ValueError('Choose Earth or Moon central body')
    t=source['transform']
    fields={'source_frame','rotation_to_agc','angular_velocity_agc_rad_s',
            'origin_position_agc_m','origin_velocity_agc_m_s','epoch','provenance'}
    if not isinstance(t,dict) or set(t)!=fields:raise ValueError('Explicit instantaneous transform required')
    for key in ('source_frame','provenance'):
        if not isinstance(t[key],str) or not t[key].strip():raise ValueError(key+' is required')
    # An instantaneous transform must not silently propagate a different epoch.
    if epoch_seconds(t['epoch'],source['epoch'])!=0:
        raise ValueError('Transform and source state epochs must agree')
    matrix=rotation(t['rotation_to_agc'])
    position=vector(source['position_m'],'Position');velocity=vector(source['velocity_m_s'],'Velocity')
    omega=vector(t['angular_velocity_agc_rad_s'],'Angular velocity')
    origin=vector(t['origin_position_agc_m'],'Origin position')
    origin_velocity=vector(t['origin_velocity_agc_m_s'],'Origin velocity')
    def multiply(v):return [sum(a*b for a,b in zip(row,v)) for row in matrix]
    r=multiply(position);v=multiply(velocity)
    cross=[omega[1]*r[2]-omega[2]*r[1],omega[2]*r[0]-omega[0]*r[2],omega[0]*r[1]-omega[1]*r[0]]
    result=dict(position_m=[a+b for a,b in zip(origin,r)],
                velocity_m_s=[a+b+c for a,b,c in zip(origin_velocity,v,cross)],
                epoch_seconds=epoch_seconds(source['epoch'],source['clock_zero']),sphere=source['sphere'])
    vector(result['position_m'],'Converted position');vector(result['velocity_m_s'],'Converted velocity')
    return result

def convert_uniform_epoch(value, target_scale):
    """Explicit TT(TAI) conversion; no UTC, historical ET or TDB inference.

    IERS: TT(TAI) = TAI + 32.184 s by convention.
    https://www.iers.org/SharedDocs/Glossareintraege/EN/T/tt
    Input/output retain split Julian day and decimal-second strings.
    """
    # Reuse the full schema/range check without subtracting large floats.
    epoch_seconds(value, value)
    if target_scale not in ('TAI', 'TT'):
        raise ValueError('Target must be TAI or TT')
    with localcontext() as context:
        context.prec = max(50, len(value['seconds']) + 20)
        seconds = Decimal(value['seconds'])
        if value['scale'] != target_scale:
            seconds += Decimal('32.184') if target_scale == 'TT' else Decimal('-32.184')
        day = value['day']
        if seconds < 0:
            day -= 1
            seconds += 86400
        elif seconds >= 86400:
            day += 1
            seconds -= 86400
        result = dict(day=day, seconds=format(seconds, 'f'), scale=target_scale)
        epoch_seconds(result, result)
        return result

"""Logical ST-124 resolver conversion words for the original AS-512 minor loop.

GFP_DATA_PACK P.CDFG=2016/5.625 and P.CPBG=2016 define the fine and
backup scales. MINOR_LOOP reads Z/Y/X on 353/363/223; the PIO requests
start the NEXT axis conversion in the real LVDA. This module supplies
already-converted words for the initialized NORMAL FINE sequence by default.
An explicit sampled adapter also maps known normal-order backup requests.
It does not emulate excitation, multiplexing delay, backup switching,
optical alignment, or calibrated converter errors. The LVDC host separately
models the PIO217 special-counter gate at instruction boundaries; its clock
interpolation is an explicit estimate from the flight-program nominal test.
"""
import math

FINE_PERIOD_DEGREES = 5.625
BACKUP_PERIOD_DEGREES = 180.
COUNTS_PER_PERIOD = 2016
# Request ports name the NEXT conversion, not the result being returned.
# ML000 EXM 3,1,03 executes PIO353 (Z read, start Y);
# ML100 EXM 3,0,03 executes PIO363 (Y read, start X);
# ML200 EXM 2,1,03 executes PIO223 (X read, start Z).
FINE_READ_PORTS = (0o223, 0o363, 0o353)  # result X roll, Y pitch, Z yaw


def pack(a, b, disagreement=False):
    """Raw converter counters, including diagnostic values 2016..2047."""
    if any(type(v) is not int or not 0 <= v < 2048 for v in (a, b)):
        raise ValueError('Two unsigned 11-bit resolver counters required')
    if type(disagreement) is not bool:
        raise ValueError('Explicit Boolean disagreement bit required')
    return (int(disagreement) << 25) | (a << 14) | b


def unpack(word):
    if type(word) is not int or not 0 <= word < (1 << 26) or word & 0x3800:
        raise ValueError('Invalid resolver word or reserved bits')
    return (word >> 14) & 2047, word & 2047, bool(word & (1 << 25))


def ideal_count(angle_degrees, *, backup=False):
    """Ideal floor quantizer; real converter phase must be calibrated separately."""
    if type(angle_degrees) not in (int, float) or not math.isfinite(angle_degrees):
        raise ValueError('Finite resolver angle required')
    if type(backup) is not bool:
        raise ValueError('Boolean backup selection required')
    period = BACKUP_PERIOD_DEGREES if backup else FINE_PERIOD_DEGREES
    return min(COUNTS_PER_PERIOD-1,
               math.floor((angle_degrees % period)*COUNTS_PER_PERIOD/period))


def ideal_inputs(angles_degrees):
    """Normal fine-sequence results from explicit X/Y/Z gimbal angles, degrees.

Both redundant counters receive the same ideal value. Counter disagreement
is supplied explicitly with pack(), never inferred from this ideal model.
    No attitude-to-gimbal transform or inertial reference is assumed here.
    The caller MUST reject a changed PIO sequence or backup selection; a
    physical multiplexer must replace this adapter for those operating modes.
"""
    if len(angles_degrees) != 3:
        raise ValueError('Explicit X/Y/Z gimbal angles required')
    result = []
    for port, angle in zip(FINE_READ_PORTS, angles_degrees):
        count = ideal_count(angle)
        result.append(dict(port=port, value=pack(count, count)))
    return result

def sampled_backup_inputs(angles_degrees, pio_words):
    """Sampled AS-512 normal-order fine/backup results, not a timed converter.

    Commands select the NEXT axis. Special DOM conversions, alternate
    multiplexer order and within-sample transitions are not represented.
    """
    if len(angles_degrees)!=3 or len(pio_words)!=2:
        raise ValueError('Three angles and two AS-512 resolver words required')
    ports=[]
    for word in pio_words:
        if type(word) is not int or not 0<=word<1<<26:raise ValueError('Invalid resolver instruction pair')
        for shift in (13,0):
            instruction=(word>>shift)&8191
            if instruction&31!=0o12:raise ValueError('Unsupported resolver instruction')
            ports.append(instruction>>5)
    z,special,y,x=ports
    if z not in (0o223,0o203) or special!=0o203 or y not in (0o353,0o273) or x not in (0o363,0o303):
        raise ValueError('Unsupported resolver request sequence')
    backup=(x==0o303,y==0o273,z==0o203)
    # Read X while requesting Z, read Y while requesting X, read Z while requesting Y.
    values=[]
    for port,angle,mode in zip((z,x,y),angles_degrees,backup):
        count=ideal_count(angle,backup=mode)
        values.append(dict(port=port,value=pack(count,count)))
    return values,backup

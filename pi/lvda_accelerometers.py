"""ST-124/LVDA digital velocity counters, not a calibrated inertial platform.

AS-512 ACCELEROMETER_READ AR100 masks channel A at bits 14..25 and
channel B at bits 0..11. GFP_DATA_PACK labels raw counts .05 m/second.
Inputs here are *specific-force integrals in platform axes*, not inertial
velocity differences (which also include gravity). Optical phase, alignment,
sensor errors and mechanical response must be established by the caller.
"""
import copy
import math

QUANTUM_M_S = .05
PORTS = (0o127, 0o117, 0o107)


def pack(a, b):
    if any(type(x) is not int or not 0 <= x < 4096 for x in (a, b)):
        raise ValueError('Two unsigned 12-bit counter values required')
    return (a << 14) | b


def unpack(word):
    if type(word) is not int or not 0 <= word < (1 << 26) or word & 0x3000:
        raise ValueError('Invalid LVDA dual-counter word or reserved bits')
    return word >> 14, word & 4095


def changes(previous, current):
    """Signed modulo differences, as AR100; half-range ambiguity is rejected."""
    old = unpack(previous)
    new = unpack(current)
    result = []
    for a, b in zip(old, new):
        d = (b-a) & 4095
        if d == 2048:
            raise ValueError('Ambiguous half-range counter difference')
        result.append(d-4096 if d > 2048 else d)
    return tuple(result)


class Accelerometers:
    def __init__(self, initial_words, phase_m_s):
        if len(initial_words) != 3 or len(phase_m_s) != 3:
            raise ValueError('Three explicit axis words and phases required')
        self.counts = [list(unpack(w)) for w in initial_words]
        self.phase = []
        for pair in phase_m_s:
            if len(pair) != 2 or any(type(x) not in (int, float) or not math.isfinite(x)
                                    or not 0 <= x < QUANTUM_M_S for x in pair):
                raise ValueError('Explicit encoder phases in [0, .05) required')
            self.phase.append(list(pair))
        self.totals = [[0, 0] for _ in range(3)]
        self.last_read_totals = copy.deepcopy(self.totals)
        self.cycle = -1
        self.fault = None

    def integrate(self, channel_delta_v):
        """Six independently calibrated increments: [[Xa,Xb],[Ya,Yb],[Za,Zb]]."""
        if self.fault:
            raise ValueError('Accelerometer fault latched: '+self.fault)
        try:
            if len(channel_delta_v) != 3 or any(len(p) != 2 for p in channel_delta_v):
                raise ValueError('Three pairs of specific-force integrals required')
            counts, phase, totals = copy.deepcopy((self.counts, self.phase, self.totals))
            for axis, pair in enumerate(channel_delta_v):
                for channel, dv in enumerate(pair):
                    if type(dv) not in (int, float) or not math.isfinite(dv):
                        raise ValueError('Finite specific-force integral required')
                    value = phase[axis][channel]+dv
                    if not math.isfinite(value/QUANTUM_M_S):
                        raise ValueError('Velocity integral overflow')
                    pulses = math.floor(value/QUANTUM_M_S)
                    total = totals[axis][channel]+pulses
                    if abs(total-self.last_read_totals[axis][channel]) >= 2048:
                        raise ValueError('Velocity counter aliases between published samples')
                    phase[axis][channel] = value-pulses*QUANTUM_M_S
                    counts[axis][channel] = (counts[axis][channel]+pulses) & 4095
                    totals[axis][channel] = total
        except (ValueError, TypeError, OverflowError) as error:
            self.fault = str(error)
            raise ValueError(self.fault) from error
        self.counts, self.phase, self.totals = counts, phase, totals

    def sample(self, cycle):
        if self.fault:
            raise ValueError('Accelerometer fault latched: '+self.fault)
        if type(cycle) is not int or cycle < 0 or cycle <= self.cycle:
            raise ValueError('Strictly increasing LVDC sample cycle required')
        self.cycle = cycle
        self.last_read_totals = copy.deepcopy(self.totals)
        return [dict(port=p, value=pack(*counts), cycle=cycle)
                for p, counts in zip(PORTS, self.counts)]

    def snapshot(self):
        return dict(counts=copy.deepcopy(self.counts), phase_m_s=copy.deepcopy(self.phase),
                    total_counts=copy.deepcopy(self.totals), cycle=self.cycle, fault=self.fault,
                    flight_calibration_verified=False)

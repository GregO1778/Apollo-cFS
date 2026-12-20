"""Crew THC choices from original N85 residuals; no plant-state feedback."""
import math
CONTACTS=((0o100,0o200),(0o400,0o1000),(0o2000,0o4000))
def translation_word(residuals, deadband_m_s=.06):
    values=list(residuals)
    if len(values)!=3 or not all(math.isfinite(x) for x in values):
        raise ValueError('Three finite N85 residuals required')
    if not math.isfinite(deadband_m_s) or deadband_m_s<=0:
        raise ValueError('Positive finite deadband required')
    word=0o37777
    for value,contacts in zip(values,CONTACTS):
        if abs(value)>deadband_m_s:
            word &= ~contacts[0 if value>0 else 1]
    return word


def pulse_seconds(residuals, deadband_m_s=.06, max_pulse_s=1.):
    """Conservative crew pulse estimate; wait for a fresh display afterward.

    0.2 m/s2 is an explicit planning estimate, not measured vehicle feedback.
    The 20 ms grid matches the coupled input boundary.
    """
    if not math.isfinite(max_pulse_s) or not .1<=max_pulse_s<=10:
        raise ValueError('Crew pulse limit must be between 0.1 and 10 seconds')
    residuals=list(residuals)
    word=translation_word(residuals,deadband_m_s)
    if word==0o37777:return 0.
    # Near the endpoint, revert to short trim pulses to limit display-lag overshoot.
    if max(abs(x) for x in residuals)<1.:max_pulse_s=min(max_pulse_s,1.)
    smallest=min(abs(x) for x in residuals if abs(x)>deadband_m_s)
    return max(.1,min(max_pulse_s,math.floor(smallest/.2/.02)*.02))

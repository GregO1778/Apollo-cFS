"""Offline cross-checks of FP8 recovery with an independent lunar orbit reference."""
import math
from v47_orbit_reference import propagate
from cold_navigation_reference import transform
from ags_repeated_recovery import CASES


def require(ok, why):
    if not ok:
        raise ValueError(why)


def navigation(f):
    p = f['proof']
    a, b, c = (f[k] for k in ('pre_outage', 'before_connect', 'final'))
    require(a['seconds'] < b['seconds'] < c['seconds'], 'physical time')
    require(a['fuel_kg'] == b['fuel_kg'] == c['fuel_kg'] >= 0 and
            math.isfinite(a['fuel_kg']), 'coast inventory')
    epoch = p['attachment_epoch'] + b['seconds']
    age = epoch - p['load_epoch']
    dt = p['navigation_epoch'] + p['ags_k_seconds'] - epoch
    require(0 <= age <= 300 and abs(dt) <= 2.1, 'navigation time')
    sign = -1 if dt < 0 else 1
    state = propagate(b['position_m'] + [sign*x for x in b['velocity_m_s']], abs(dt), step=.025)
    state = state[:3] + [sign*x for x in state[3:]]
    if p.get('cold_navigation'):
        state = transform(p['cold_navigation']['alignment'], state)
    bounds = [512*.3048+.001*age**2]*3 + [.5*.3048+.002*age]*3
    errors = [x-y for x,y in zip(p['navigation_state'], state, strict=True)]
    require(len(errors)==6 and all(abs(x)<=y for x,y in zip(errors,bounds)), 'navigation residual')
    return dict(epoch=epoch,offset=dt,errors=errors,bounds=bounds,
                final=[c['seconds'],c['fuel_kg'],c['rcs']['fuel_kg'],*c['position_m'],*c['velocity_m_s']])


def audit(case, f):
    require(f['passed'] is True, case)
    if case in CASES:
        from ags_outage_recovery_evidence import assess
        rows = f['recoveries']
        require(tuple(x['outage_duration_s'] for x in rows)==CASES[case], 'outage profile')
        require(rows[0]['final']==rows[1]['pre_outage'], 'continuous plant')
    else:
        rows = [f]
        if case=='erased':
            from cold_powered_evidence import assess
        elif case=='calibrated':
            from ags_calibrated_handoff_evidence import assess
        elif case=='transient':
            from ags_transient_recovery import assess
        elif case in ('loss-LM','loss-AGS'):
            from guidance_core_fault import assess
            require(f['readback_injection'] is True, 'missing fault provenance')
            require(f['core_fault']==case[5:], 'wrong core')
        else:
            raise ValueError(case)
    results = []
    for row in rows:
        report = assess(row)
        require(report['passed'], report.get('failures'))
        if case.startswith('loss-'):
            results.append(dict(final=[row['after'][k] for k in ('seconds','fuel_kg')]))
        else:
            results.append(navigation(row))
    return results

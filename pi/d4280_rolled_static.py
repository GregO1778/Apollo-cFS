"""Reviewed D-4280 rolled static trace samples with explicit applicability.

These are digitized plot traces, not original numerical tunnel measurements.
No flight-model extrapolation or dynamic roll damping is supplied here.
"""
import hashlib
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CATALOG_SHA256 = 'cc87d6fa2bbafe58b46076275a07c794f629680e8fa95a523f87884224eeec0a'


def load():
    raw = (ROOT/'references/d4280-rolled-static-v1.json').read_bytes()
    if hashlib.sha256(raw).hexdigest() != CATALOG_SHA256:
        raise ValueError('Aerodynamic extraction changed without source review')
    data = json.loads(raw)
    keys = set()
    for curve in data['curves']:
        key = curve['coefficient'], curve['mach'], curve['canard_roll_deg']
        if key in keys:
            raise ValueError('Duplicate aerodynamic curve')
        keys.add(key)
        previous = -math.inf
        for row in curve['rows']:
            if not all(type(row[x]) in (int,float) and math.isfinite(row[x]) for x in ('alpha_deg','pixel_y','coefficient')):
                raise ValueError('Finite trace samples required')
            if row['alpha_deg'] <= previous:
                raise ValueError('Ordered trace samples required')
            previous = row['alpha_deg']
            expected = (curve['zero_pixel_y']-row['pixel_y'])/curve['pixels_per_coefficient']
            if abs(expected-row['coefficient']) > 5.01e-7:
                raise ValueError('Stacked-curve zero or ordinate conversion mismatch')
    if keys != {(c,.5,p) for c in ('CN','CA','CY','Cm','Cn','Cl') for p in (-30,-60)}:
        raise ValueError('Complete reviewed Figure 6 curve set required')
    return data


def coefficient(name, *, mach, canard_roll_deg, alpha_deg, allow_trace_interpolation=False):
    for x in (mach, canard_roll_deg, alpha_deg):
        if type(x) not in (int,float) or not math.isfinite(x):
            raise ValueError('Finite aerodynamic coordinates required')
    if type(allow_trace_interpolation) is not bool:
        raise ValueError('Explicit interpolation choice required')
    curves = [c for c in load()['curves'] if (c['coefficient'],c['mach'],c['canard_roll_deg']) == (name,mach,canard_roll_deg)]
    if len(curves) != 1:
        raise ValueError('No reviewed curve at this Mach and canard roll')
    curve = curves[0]; rows = curve['rows']
    if not rows[0]['alpha_deg'] <= alpha_deg <= rows[-1]['alpha_deg']:
        raise ValueError('Angle outside reviewed trace; no periodic extension')
    exact = next((row for row in rows if row['alpha_deg'] == alpha_deg), None)
    if exact:
        value = exact['coefficient']; classification = 'digitized_plot_trace_sample'
        bracket = [alpha_deg,alpha_deg]
    else:
        if not allow_trace_interpolation:
            raise ValueError('Between-sample values require explicit engineering interpolation')
        left,right = next((a,b) for a,b in zip(rows,rows[1:]) if a['alpha_deg'] < alpha_deg < b['alpha_deg'])
        fraction = (alpha_deg-left['alpha_deg'])/(right['alpha_deg']-left['alpha_deg'])
        value = left['coefficient']+fraction*(right['coefficient']-left['coefficient'])
        bracket = [left['alpha_deg'],right['alpha_deg']]
        classification = 'engineering_trace_interpolation'
    return dict(value=value, classification=classification, bracket_deg=bracket,
                source_measurement_bound=curve['source_measurement_bound'],
                trace_ordinate_read_bound=curve['ordinate_read_bound_pixels']/curve['pixels_per_coefficient'],
                trace_angle_read_bound_deg=curve['angle_read_bound_deg'],
                interpolation_error_bound=None if not exact else 0.,
                total_physical_uncertainty_bound=None,
                source_sha256=curve['source_sha256'],
                dynamic_roll_damping_supplied=False,
                flight_model_qualified=False)

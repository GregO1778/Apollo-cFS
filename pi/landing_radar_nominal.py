"""Nominal LM10 landing-radar beam axes from LMA790-3-LM figure 2.2-12.

Angles and mounting are published design values, not measured LM-12 alignment.
No response, beamwidth, return power or calibration uncertainty is inferred.
"""
import math

SOURCE = 'LMA790-3-LM, LM10 and subsequent, volume 1, figure 2.2-12, page 2.2-25'

def beam_geometry(position):
    """Return unit vectors in the original Luminary navigation-base frame."""
    if type(position) is not int or position not in (1, 2):
        raise ValueError('Landing antenna position must be 1 or 2')
    xi = math.radians(20 + 22/60 + 48/3600)
    lam = math.radians(13 + 59/60 + 22/3600)
    tilt = math.radians(24 if position == 1 else 0)
    pivot = math.radians(6)
    ax = [math.cos(tilt), math.sin(pivot)*math.sin(tilt), math.cos(pivot)*math.sin(tilt)]
    ay = [0., math.cos(pivot), -math.sin(pivot)]
    az = [-math.sin(tilt), math.sin(pivot)*math.cos(tilt), math.cos(pivot)*math.cos(tilt)]
    x, y, z = math.cos(lam)*math.sin(xi), math.sin(lam), math.cos(lam)*math.cos(xi)
    def convert(d):
        return [-d[0]*az[i] + d[1]*ay[i] + d[2]*ax[i] for i in range(3)]
    return dict(position=position,
                velocity_directions_navigation=[convert(d) for d in ([x,y,-z],[x,-y,-z],[-x,-y,-z])],
                altimeter_direction_navigation=convert([math.sin(xi),0.,-math.cos(xi)]),
                antenna_axes_navigation=[ax,ay,az], source=SOURCE,
                measured_flight_alignment=False)

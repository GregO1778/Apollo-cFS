"""Synthetic inbound conic for entry integration tests, not a flight load."""
import math


def initial_state(mu, radius, start_altitude=1500000., interface_altitude=120000.,
                  interface_speed=11000., interface_fpa_deg=-6.5):
    values=(mu,radius,start_altitude,interface_altitude,interface_speed,interface_fpa_deg)
    if any(type(v) not in (int,float) or not math.isfinite(v) for v in values):
        raise ValueError('Finite conic inputs required')
    if mu<=0 or radius<=0 or not start_altitude>interface_altitude>0 or interface_speed<=0 or not -90<interface_fpa_deg<0:
        raise ValueError('Inbound entry interface and higher starting radius required')
    r0=radius+start_altitude; ri=radius+interface_altitude
    energy=interface_speed**2/2-mu/ri
    angular=ri*interface_speed*math.cos(math.radians(interface_fpa_deg))
    tangential=angular/r0
    radial_squared=2*(energy+mu/r0)-tangential**2
    if radial_squared<=0:raise ValueError('Conic does not reach starting altitude inbound')
    return dict(position_m=[0.,0.,-r0],velocity_m_s=[tangential,0.,math.sqrt(radial_squared)],
                provenance='Synthetic inbound two-body initialization before the flight run; conserved conic energy/angular momentum. No trajectory forcing after initialization.',
                nominal_vacuum_interface=dict(altitude_m=interface_altitude,speed_m_s=interface_speed,fpa_deg=interface_fpa_deg),
                historical_initial_state=False)

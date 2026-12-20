"""Separate CM twelve-jet entry interface, source wires and estimated mounts.

Artemis CM_ENTRY_DIGITAL_AUTOPILOT YJETCODE/P/RJCODE and ERASABLE_ASSIGNMENTS
define the channel masks. This is not the sixteen-jet service-module wiring.
The ideal symmetric geometry is a documented engineering estimate.
"""
import math
from csm_control_acceptance import configuration as csm_configuration
from csm_sps_loads import catalog
from agc_p27 import apply_block


def jets(radius_m=1.5, thrust_n=413.7, isp_s=280., response_s=.01, pitch_yaw_lever_m=.75):
    for value in (radius_m, thrust_n, isp_s, response_s, pitch_yaw_lever_m):
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError('Positive finite CM entry actuator parameters required')
    r = radius_m; t = pitch_yaw_lever_m
    # Each signed pair gives a pure body-axis couple; individual translation
    # remains represented if one jet fires. Actual cants/locations are not known.
    rows = {5: [([0,0,t],[1,0,0]), ([0,0,t],[-1,0,0]),
                ([0,0,-t],[-1,0,0]), ([0,0,-t],[1,0,0]),
                ([0,t,0],[-1,0,0]), ([0,t,0],[1,0,0]),
                ([0,-t,0],[1,0,0]), ([0,-t,0],[-1,0,0])],
            6: [([0,r,0],[0,0,1]), ([0,r,0],[0,0,-1]),
                ([0,-r,0],[0,0,-1]), ([0,-r,0],[0,0,1])]}
    return [dict(name=f'CM-CH{channel}-B{bit}', channel=channel, bit=bit,
                 location_body_m=location, direction_body=direction,
                 thrust_n=thrust_n, isp_s=isp_s, time_constant_s=response_s)
            for channel, pair in rows.items() for bit, (location,direction) in enumerate(pair,1)]


def configuration():
    c = csm_configuration()
    # Entry DAP p1092 specifies paired roll acceleration A=9.1 deg/s^2.
    # Infer nominal roll inertia from our estimated force/lever, not vice versa
    # from flight data. The pitch/yaw tensor remains an engineering estimate.
    roll_inertia = 2 * 1.5 * 413.7 / math.radians(9.1)
    c.update(dry_mass_kg=5400., dry_inertia_kg_m2=[[roll_inertia-100.,0,0],[0,4200.,0],[0,0,4200.]],
             fuel_inertia_per_kg_m2=[[1.,0,0],[0,1.,0],[0,0,1.]],
             position_m=[0.,0.,-6678166.], velocity_m_s=[math.sqrt(3.986032e14/6678166.),0.,0.],
             mu_m3_s2=3.986032e14, radius_m=6378166.)
    c['rcs'].update(fuel_kg=100., jets=jets(), provenance='Artemis entry jet masks; estimated 0.75 m pitch/yaw effective lever and 1.5 m roll lever, 413.7 N, 280 s Isp, 10 ms valves and shared 100 kg tank')
    c['provenance'] = 'Separated CM entry-attitude bench; estimated 5500 kg, source 9.1 deg/s^2 roll acceleration with inferred inertia from estimated jet lever/thrust, estimated pitch/yaw inertia and lever fitted to synthetic attitude response, ideal symmetric jets; no historical calibration. No SM separation, atmosphere, historical initial state or entry trajectory is implied.'
    return c


def load_entry_parameters(computer):
    if computer.program != 'Artemis072':
        raise ValueError('CM entry parameters require Artemis072')
    source = catalog()['source']  # Verify the already pinned Apollo 17 PDF.
    # PDF p18, printed p16, visually reviewed. Different LADPAD/LODPAD binary
    # scales explain the different words for the same published L/D = 0.27.
    report = apply_block(computer, 0o3007, [0o10510, 0o06477, 0o74500])
    # UNITW is a required PAD load, not an assembled constant. The synthetic
    # bench's inertial +Z is north. Full-unit DP cannot encode exactly +1;
    # retain the closest representable value, with a <4e-9 norm error.
    pole=apply_block(computer,0o1711,[0,0,0,0,0o37777,0o37777])
    return dict(passed=report['passed'] and pole['passed'], update=report, source=source,
                earth_pole_update=pole,earth_pole_provenance='Synthetic bench +Z north, UNITW full-unit DP; not the Apollo 17 historical pole load',
                pdf_page=18, printed_page=16, nominal_lift_drag=.27,
                trim_alpha_degrees=-18.97, complete_entry_initialization=False)

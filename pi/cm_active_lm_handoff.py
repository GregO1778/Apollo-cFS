"""Native Luminary attitude controller attached at a continuous target epoch.

The prior target was an unpowered analytic point. Mass, ports and attitude are
explicit nominal initial conditions when the finite target is materialized.
No CM state or computer memory is assigned by this handoff.
"""
from fractions import Fraction
from types import SimpleNamespace
from isolated_agc import IsolatedAgc
from lm_star_alignment import procedure
from lm_control_data import mass_properties,timed_rcs_configuration,RCS_FUEL_KG,verify_source
from p27_inputs import KEYS
from spacecraft_controls import contact_events
from lunar_environment import LunarEnvironment
from spacecraft_docking import DockingJoint,configuration
from cm_lm_docking import CmLmDocking
from cm_lm_flight_link import CmLmFlightLink


def attach(cm,vehicle,target_state,raw_advance):
    prepared=getattr(cm,'prepared_lm',None)
    if prepared is None and (getattr(cm,'bridge',None) is not None or not isinstance(getattr(cm,'target',None),Fraction)):
        raise ValueError('Native exact clock or prepared cFS LM required')
    lm=prepared if prepared is not None else IsolatedAgc('Luminary210')
    try:
        source=verify_source();props=mass_properties('ascent',1.)
        if prepared is None:
            elapsed,last=prepare_lm(lm)
            remaining=cm.target/cm.hz-elapsed
            if remaining<0:raise ValueError('LM preparation exceeds existing mission epoch')
            while remaining>10:
                elapsed+=10;capture=lm.advance_to_clock(elapsed*cm.hz)
                if capture['last_frame'] is not None:last=capture['last_frame']
                remaining=cm.target/cm.hz-elapsed
            capture=lm.advance_to_clock(cm.target)
            if capture['last_frame'] is not None:last=capture['last_frame']
        else:
            if lm.sequence!=cm.sequence:raise ValueError('Prepared cFS LM boundary differs from CM')
            last=cm.lm_last_frame
        if lm.lib.cpu_cycles()!=cm.lib.cpu_cycles():raise ValueError('Prepared LM clock differs from existing CM clock')
        target=LunarEnvironment(dict(central_body='earth',gravity=vehicle.config['gravity'],position_m=target_state['position_m'],velocity_m_s=target_state['velocity_m_s'],
            initial_state_basis='Continuous synthetic Earth reference target; 1968 full ascent LM initialized with identity port attitude and estimated 0.001 rad/s roll perturbation',
            dry_mass_kg=props['mass_kg']-RCS_FUEL_KG,fuel_kg=0.,body_rate_rad_s=[.001,0.,0.],
            imu_coarse_servo=dict(rate_rad_s=.2,lag_s=.05,provenance='Engineering estimate; no flight calibration'),
            rcs=timed_rcs_configuration(props['com_station_m'],False),
            rigid_body=dict(inertia_kg_m2=props['inertia_kg_m2'],external_body_torque_nm=[0.,0.,0.],thrust_lever_body_m=[0.,0.,0.],provenance='1968 nominal full ascent LM inertia')))
        target.elapsed=vehicle.seconds
        joint=DockingJoint(configuration());plant=CmLmDocking(vehicle,target,joint,'Synthetic common Earth inertial frame; original CM state retained')
        plant.lm_sequence=last['sequence'];plant.lm_last_cycle=last['cycle']
        adapter=AdvanceProxy(cm,raw_advance)
        if prepared is not None:cm.lm_attached=True
        link=CmLmFlightLink(adapter,lm,plant)
        return SimpleNamespace(target=target,joint=joint,link=link,computer=lm,close=(lm.close if prepared is None else lambda:None),source_sha256=source,initial_state=lm.status())
    except Exception:
        if prepared is None:lm.close()
        raise


def prepare_lm(lm):
    elapsed=Fraction(0);last=dict(sequence=0,cycle=-1)
    props=mass_properties('ascent',1.);lm.command(dict(command='wire_enable'))
    def advance(seconds):
        nonlocal elapsed,last
        remaining=Fraction(str(seconds))
        while remaining>0:
            dt=min(Fraction(1,5),remaining);lm.advance(float(dt),ceil_boundary=True);elapsed+=dt;remaining-=dt
            frames=lm.command(dict(command='wire_drain'))['frames']
            if frames:last=frames[-1]
    def keys(text):
        for key in text:
            channel=0o32 if key=='P' else 0o15
            value=0o57777 if key=='P' else KEYS[{'V':'VERB','N':'NOUN','E':'ENTER','R':'RSET'}.get(key,key)]
            lm.lib.cpu_input(channel,value);advance(.2);lm.lib.cpu_input(channel,0o77777 if key=='P' else 0);advance(.1)
        advance(2.)
    schedule=procedure();now=0.
    for event in schedule['events']:
        advance(event['at']-now);lm.lib.cpu_input(event['address'],event['value']);now=event['at']
    advance(schedule['duration']-now)
    if lm.status()['pgns_initialization']['reference_matrix_valid']!=1:raise ValueError('LM original P51 initialization failed')
    for text in ('V48E','V21E20102E','P',f'V21E+{round(props["mass_kg"]/.45359237):05d}E','P','V34E'):keys(text)
    for event in contact_events(0,dict(pgns_controls_lm=True,attitude_auto=True)):
        lm.command(dict(command='input_bit',channel=event['address']&511,bit=event['address']>>9,level=event['value']))
    for text in ('V49E','V25E+00000E+00000E+00000E','P','P'):keys(text)
    return elapsed,last


class AdvanceProxy:
    """Keep live bridge/sequence ownership while bypassing plant advance wrappers."""
    def __init__(self,computer,advance):self.computer=computer;self.advance=advance
    def __getattr__(self,name):return getattr(self.computer,name)

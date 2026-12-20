"""Attach a separately prepared CM to the actual live P12 ascent endpoint.

The LM and its flight computer are never recreated or assigned a saved state.
The CM is initialized once from the synthetic CSM orbit supplied before P12;
its pre-attachment physical history and historical flight are not qualified.
"""
import copy,math
from fractions import Fraction
from types import SimpleNamespace
from cm_star_alignment import procedure
from csm_sps_loads import load
from cm_synthetic_ephemeris import load as ephemeris
from agc_p27 import apply_block
from csm_mass_properties import vehicle
from csm_rcs_vehicle import CsmRcsVehicle
from cm_active_lm_handoff import AdvanceProxy
from cm_lm_docking import CmLmDocking
from cm_lm_flight_link import CmLmFlightLink
from spacecraft_docking import DockingJoint,configuration
from kepler_reference import propagate


def prepare_cm(c,cm_configuration=None):
    """Original P51/P27/DAP crew initialization before physical attachment."""
    c.command(dict(command='wire_enable'));raw=c.advance;raw_command=c.command;last=None
    def advance(seconds,ceil_boundary=False):
        nonlocal last
        while seconds>1e-9:
            dt=min(.2,seconds);raw(dt,ceil_boundary=True);seconds-=dt
            rows=c.command(dict(command='wire_drain'))['frames']
            if rows:last=rows[-1]
    c.advance=advance
    def command(request):
        if request.get('command')!='key':return raw_command(request)
        from p27_inputs import KEYS
        key=request['key']
        if key=='PRO':c.lib.cpu_input_bit(0o32,13,0)
        else:c.lib.cpu_input(0o15,KEYS[key])
        advance(.2)
        if key=='PRO':c.lib.cpu_input_bit(0o32,13,1)
        else:c.lib.cpu_input(0o15,0)
        advance(.1);return c.status()
    c.command=command
    def keys(text):
        for k in text:
            # Explicit contacts keep private-worker key timing on this clock.
            from p27_inputs import KEYS
            if k=='P':c.lib.cpu_input_bit(0o32,13,0)
            else:c.lib.cpu_input(0o15,KEYS[{'V':'VERB','N':'NOUN','E':'ENTER','R':'RSET'}.get(k,k)])
            advance(.2)
            if k=='P':c.lib.cpu_input_bit(0o32,13,1)
            else:c.lib.cpu_input(0o15,0)
            advance(.1)
        advance(.2)
    try:
        p=procedure();now=0
        for e in p['events']:
            advance(e['at']-now);now=e['at']
            if e['action']=='input':c.lib.cpu_input(e['address'],e['value'])
            else:
                for _ in range(abs(e['value'])):
                    if c.lib.cpu_pulse(e['address'],1 if e['value']>=0 else 3):raise ValueError('CM optical input rejected')
        advance(p['duration']-now)
        if not c.status()['pgns_initialization']['reference_matrix_valid']:raise ValueError('Original CM P51 failed')
        if not load(c)['passed'] or not ephemeris(c)['passed']:raise ValueError('Original CM guidance loads failed')
        if not apply_block(c,0o1711,[0,0,0,0,0o37777,0o37777])['passed']:raise ValueError('CM pole load failed')
        c.lib.cpu_input(0o31,0o37777)
        mass_word='27924' if cm_configuration is None else dap_mass_word(cm_configuration)
        for text in ('V48E','V24E11102E11111E','P',f'V24E+{mass_word}E+00000E','P','P','V46E'):keys(text)
        return last
    finally:c.advance=raw;c.command=raw_command


def attach(cm,lm,model,coupling,lm_raw,context,cm_last,*,cm_configuration=None):
    # Fast CDU pulses are queued by the original engine. Continue the physical
    # vehicle to a drained sensor boundary; do not reset or discard that queue.
    requested_epoch=model.elapsed
    for _ in range(51):
        if lm.status()['sensors']['cdu']==[n%32768 for n in coupling.counts]:break
        coupling.advance(.02,ceil_boundary=True)
    else:raise ValueError('No drained CDU boundary within one second of ascent endpoint')
    before=copy.deepcopy(model.snapshot());lm_before=lm.status();cursor=copy.deepcopy(coupling.last_frame)
    bridge=getattr(cm,'bridge',None)
    if bridge is None:
        target=lm.target
        if not isinstance(target,Fraction):raise ValueError('Native retained handoff requires exact logical clock')
        # Stay below the bounded ten-second request despite ceiling-cycle readback.
        while cm.lib.cpu_cycles()<lm.lib.cpu_cycles():
            next_clock=min(target,Fraction(cm.lib.cpu_cycles(),1)+Fraction(499,50)*cm.hz)
            captured=cm.advance_to_clock(next_clock)
            if captured['last_frame'] is not None:cm_last=captured['last_frame']
    else:
        if bridge is not getattr(lm,'bridge',None) or cm is not getattr(lm,'prepared_cm',None) or cm.sequence!=lm.sequence:raise ValueError('Shared prepared cFS CM and LM required')
        cm_last=lm.cm_last_frame
    if cm.lib.cpu_cycles()!=lm.lib.cpu_cycles():raise ValueError('CM preparation is later than the ascent endpoint')
    ref=context['target_reference'];config=vehicle() if cm_configuration is None else copy.deepcopy(cm_configuration);state=propagate(ref['position_m'],ref['velocity_m_s'],model.elapsed-ref['seconds'],model.mu)
    config.update(position_m=state['position_m'],velocity_m_s=state['velocity_m_s'],mu_m3_s2=model.mu,radius_m=model.radius,gravity=copy.deepcopy(model.config.get('gravity')))
    config['provenance']+='; CM initialized once from pre-P12 synthetic lunar reference at actual ascent endpoint'
    p=CsmRcsVehicle(config);p.seconds=model.elapsed
    if cm_last:p.sequence=cm_last['sequence'];p.last_cycle=cm_last['cycle']
    st=cm.status();p.words.update({5:st['channel5'],6:st['channel6'],0o11:st['channel11']});p.navigation.consume(0o12,st['channel12'])
    joint=DockingJoint(configuration());plant=CmLmDocking(p,model,joint,'Common Moon-centered inertial frame; actual powered LM retained')
    if cursor:plant.lm_sequence=cursor['sequence'];plant.lm_last_cycle=cursor['cycle']
    if bridge is None:link=CmLmFlightLink(cm,AdvanceProxy(lm,lm_raw),plant)
    else:
        from c1_cfs_powered import CfsLmComputer
        cm.advance=lambda seconds,ceil_boundary=False:CfsLmComputer.advance(cm,seconds,ceil_boundary)
        lm.cm_attached=True
        link=CmLmFlightLink(cm,lm,plant)
    checks=dict(bounded_live_sensor_handoff=0<=model.elapsed-requested_epoch<=1.0001,lm_vehicle_unchanged=before==model.snapshot(),lm_computer_unchanged=lm_before==lm.status(),same_lm_object=plant.lm is model,output_cursor_retained=plant.lm_sequence==cursor['sequence'],common_clock=abs(model.elapsed-cm.lib.cpu_cycles()/float(cm.hz))<1e-7)
    if not all(checks.values()):raise ValueError('Retained ascent handoff changed the live LM')
    return SimpleNamespace(cm=p,target=model,joint=joint,plant=plant,link=link,computer=lm,checks=checks,initial_state=lm_before,sensor_wait_s=model.elapsed-requested_epoch,source_sha256=None,close=lambda:None)


def dap_mass_word(config):
    """Validate finite initial inventory before sending original V48 mass entry."""
    p=CsmRcsVehicle(config)
    if p.sps is None:raise ValueError('Intact CM/SM preflight inventory required')
    pounds=round(p.snapshot()['mass_kg']/.45359237)
    if not 1<=pounds<=99999:raise ValueError('Initial CSM mass exceeds five-digit crew entry')
    return f'{pounds:05d}'

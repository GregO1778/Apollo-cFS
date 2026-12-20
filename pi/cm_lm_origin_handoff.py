"""Retain both computers and spacecraft while a withdrawn CM changes origin.

This changes only the physical coordinate representation after connector release.
It does not load an AGC state vector or supply Earth-return targeting.
"""
import copy,math
from csm_origin_handoff import transfer as translate

def transfer(link,gravity,**origin):
    p=link.plant;cm,lm,j=p.cm,p.lm,p.joint
    if link.fault or p.fault or link.phase!='ready':raise ValueError('Healthy idle flight-link boundary required')
    if getattr(p,'origin_transfer',None) is not None:raise ValueError('Independent-origin handoff already performed')
    if j.fault or j.phase!='released' or any(j.ring_latches):raise ValueError('Physically released connector required')
    if link.cm_radar_target is not None:raise ValueError('CM radar target requires an explicit cross-origin adapter before transfer')
    if cm.fault or (cm.sps is not None and cm.sps.command) or lm.engine:raise ValueError('Healthy unpowered coast required')
    if lm.external_wrench is None:raise ValueError('LM requires its zero held-load representation')
    if any(c.status().get('failure') for c in (link.cm,link.lm)):raise ValueError('Healthy original computers required')
    cycles=[c.lib.cpu_cycles() for c in (link.cm,link.lm)]
    if cycles[0]!=cycles[1] or abs(cm.seconds-lm.seconds)>1e-8 or abs(cm.seconds-cycles[0]/float(link.cm.hz))>1e-8:raise ValueError('Common computer and spacecraft epoch required')
    delta=[a-b for a,b in zip(cm.position,lm.position)];distance=math.hypot(*delta)
    if distance<200 or sum(x*(a-b) for x,a,b in zip(delta,cm.velocity,lm.velocity))<=0:raise ValueError('Completed outward withdrawal required')
    for body in (cm,lm):
        wrench=body.external_wrench
        if wrench is not None and (set(wrench)!={'force_inertial_n','torque_body_nm'} or any(wrench['force_inertial_n']) or any(wrench['torque_body_nm'])):raise ValueError('Released loads must be zero before origin transfer')
    candidate=cm._transaction_copy();candidate.external_wrench=None
    candidate,record=translate(candidate,gravity,**origin)
    record.update(cm_cycles=cycles[0],lm_cycles=cycles[1],withdrawal_range_m=distance,
        connector_history_retained=True,computer_state_modified=False,
        guidance_state_vector_loaded=False,earth_return_targeting_validated=False)
    # All validation occurs before committing; retain every caller's object identity.
    cm.__dict__.update(candidate.__dict__)
    p.origin_transfer=copy.deepcopy(record);p.frame_basis=origin['frame_basis']+'; independently propagated spacecraft origins after physical withdrawal'
    return copy.deepcopy(record)

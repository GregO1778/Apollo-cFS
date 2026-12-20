"""Paired original-engine transport check across an independent-origin change.

Synthetic already-separated initial conditions; this is not a flown departure,
flight navigation initialization, or Earth-return targeting acceptance.
"""
import copy,json
from contextlib import ExitStack
from pathlib import Path
from isolated_agc import IsolatedAgc
from c1_cfs_powered import CfsLmComputer
from csm_rcs_vehicle import CsmRcsVehicle
from lunar_environment import LunarEnvironment
from ephemeris_gravity import EphemerisGravity
from spacecraft_docking import DockingJoint,configuration
from cm_lm_docking import CmLmDocking
from cm_lm_flight_link import CmLmFlightLink
from cm_lm_origin_handoff import transfer
from evidence_encoding import value


def execute(cm=None,lm=None,ags=None):
    if cm is None and lm is None:
        with ExitStack() as stack:
            computers=[IsolatedAgc(p) for p in ('Artemis072','Luminary210','FP8')]
            for c in computers:stack.callback(c.close)
            return execute(*computers)
    cfg=json.loads((Path(__file__).parent/'scenarios/cm-origin-handoff-bench.json').read_text())
    a=CsmRcsVehicle(cfg['vehicle'])
    b=LunarEnvironment(dict(dry_mass_kg=5000.,fuel_kg=0.,position_m=[1999750.,0.,0.],velocity_m_s=[-1.,1500.,0.],initial_state_basis='Synthetic separated pair; not a flown departure',rigid_body=dict(inertia_kg_m2=[[10000.,0.,0.],[0.,20000.,0.],[0.,0.,30000.]],external_body_torque_nm=[0.,0.,0.],thrust_lever_body_m=[0.,0.,0.],provenance='Engineering origin-transport fixture')))
    b.gravity=copy.deepcopy(a.gravity)
    j=DockingJoint(configuration());j.phase='released'
    p=CmLmDocking(a,b,j,'Common synthetic inertial axes before translation')
    for c in (cm,lm):c.command(dict(command='wire_enable'))
    link=CmLmFlightLink(cm,lm,p,ags=ags)
    original_ids=[id(x) for x in (a,b,j,cm,lm)]
    for _ in range(5):link.step()
    before=dict(cm=cm.status(),lm=lm.status(),plant=p.snapshot())
    d=cfg['destination'];g=EphemerisGravity(d['mu_m3_s2'],d['radius_m'],d['gravity'],d['third_body_ephemeris'])
    args=copy.deepcopy(cfg['handoff']);t=a.seconds;acc=args['origin_acceleration_m_s2']
    args['origin_position_m']=[x+.5*y*t*t for x,y in zip(args['origin_position_m'],acc)]
    args['origin_velocity_m_s']=[x*t for x in acc]
    record=transfer(link,g,**args)
    checks=dict(same_objects=original_ids==[id(x) for x in (p.cm,p.lm,p.joint,link.cm,link.lm)],cm_state_unchanged=before['cm']==cm.status(),lm_state_unchanged=before['lm']==lm.status(),lm_unchanged=before['plant']['lm']==b.snapshot(),navigation_unchanged=before['plant']['cm']['navigation']==a.snapshot()['navigation'])
    for _ in range(5):link.step()
    checks.update(healthy=not link.fault and not p.fault,common_clock=a.seconds==b.seconds,connector_released=j.phase=='released' and not any(j.ring_latches))
    return dict(passed=all(checks.values()),checks=checks,record=record,plant=p.snapshot(),link=link.snapshot(),historical_return_validated=False,actual_departure_prefix=False)


def acceptance(lm):
    a,b=execute(),execute(CfsLmComputer(lm.bridge,'CM'),lm)
    checks={k:value(a[k])==value(b[k]) for k in ('passed','checks','record','plant')}
    for k in ('output_sha256','boundaries','cm_cycles','lm_cycles'):checks['link.'+k]=a['link'][k]==b['link'][k]
    checks.update(native=a['passed'],cfs=b['passed'],cfs_feedback=b['link']['ags_feedback_connected'])
    return dict(passed=all(checks.values()),checks=checks,native=a,cfs=b)

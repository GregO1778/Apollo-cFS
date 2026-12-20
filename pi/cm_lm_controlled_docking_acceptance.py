"""Original CM translation and LM attitude hold through physical terminal docking.

Synthetic separated lunar initial conditions and 1968 nominal LM parameters.
This tests active LM control in the shared plant, not guided rendezvous.
"""
import json, math
from pathlib import Path
from contextlib import ExitStack
from isolated_agc import IsolatedAgc
from lm_star_alignment import procedure
from lm_control_data import mass_properties, timed_rcs_configuration, verify_source, RCS_FUEL_KG
from p27_inputs import KEYS
from spacecraft_controls import contact_events
from cm_lm_adapter_acceptance import configuration, CsmRcsVehicle, LunarEnvironment, MU, RADIUS
from spacecraft_docking import DockingJoint, configuration as joint_configuration
from cm_lm_docking import CmLmDocking
from cm_lm_flight_link import CmLmFlightLink
from reference_frames import gimbal_angles


def run(cm=None,lm=None,ags=None,*,departure=False):
    if type(departure) is not bool:raise ValueError("Explicit departure selection required")
    if cm is None and lm is None:
        with ExitStack() as stack:
            computers=[]
            for program in ('Artemis072','Luminary210','FP8'):
                computer=IsolatedAgc(program);stack.callback(computer.close);computers.append(computer)
            return run(*computers,departure=departure)
    if cm is None or lm is None:raise ValueError('Both AGC adapters required')
    source=verify_source();props=mass_properties('descent',1.)
    for computer in (cm,lm):computer.command(dict(command='wire_enable'))
    last=[dict(sequence=0,cycle=-1),dict(sequence=0,cycle=-1)]
    link=None
    def advance(seconds):
        steps=round(seconds/.02)
        if abs(steps*.02-seconds)>1e-7:raise ValueError('Shared 20 ms boundary required')
        for _ in range(steps):
            if link is not None:link.step();continue
            cm.advance(.02,ceil_boundary=True)
            if getattr(cm,'bridge',None) is None:lm.advance(.02,ceil_boundary=True)
            else:lm.sequence=cm.sequence
            if ags is not None:ags.advance(.02,ceil_boundary=True)
            for i,computer in enumerate((cm,lm)):
                rows=computer.command(dict(command='wire_drain'))['frames']
                if rows:last[i]=rows[-1]
    def keys(text,target='LM'):
        computer=lm if target=='LM' else cm
        for key in text:
            if link is not None:
                link.key(target,{'V':'VERB','N':'NOUN','E':'ENTER','R':'RSET','P':'PRO'}.get(key,key));continue
            channel=0o32 if key=='P' else 0o15
            value=0o57777 if key=='P' else KEYS[{'V':'VERB','N':'NOUN','E':'ENTER','R':'RSET'}.get(key,key)]
            computer.lib.cpu_input(channel,value);advance(.2)
            computer.lib.cpu_input(channel,0o77777 if key=='P' else 0);advance(.1)
        advance(2.)
    advance(2.);keys('RV37E00E','CM');cm.lib.cpu_input(0o30,0o37777&~0o20400)
    schedule=procedure();now=0.
    for event in schedule['events']:
        advance(event['at']-now);lm.lib.cpu_input(event['address'],event['value']);now=event['at']
    advance(schedule['duration']-now)
    if lm.status()['pgns_initialization']['reference_matrix_valid']!=1:raise ValueError('P51 failed')
    for text in ('V48E','V21E20102E','P',f'V21E+{round(props["mass_kg"]/.45359237):05d}E','P','V34E'):keys(text)
    for event in contact_events(0,dict(pgns_controls_lm=True,attitude_auto=True)):
        if getattr(lm,'bridge',None) is not None:lm.lib.cpu_input_bit(event['address']&511,event['address']>>9,event['value'])
        else:lm.command(dict(command='input_bit',channel=event['address']&511,bit=event['address']>>9,level=event['value']))
    cm.lib.cpu_input(0o31,0o37777)
    for text in ('V48E','V24E11101E11111E','P','V24E+23369E+00000E','P','P','V46E'):keys(text,'CM')
    c=configuration();c.update(mu_m3_s2=MU,radius_m=RADIUS,gravity=None,position_m=[-6.8,0.,2000000.],velocity_m_s=[0.,0.,0.])
    a=CsmRcsVehicle(c)
    b=LunarEnvironment(dict(imu_coarse_servo=dict(rate_rad_s=.2,lag_s=.05,provenance='Engineering estimate; rate and lag not flight calibrated'),dry_mass_kg=props['mass_kg']-RCS_FUEL_KG,fuel_kg=0.,position_m=[0.,0.,2000000.],velocity_m_s=[0.,0.,0.],
        body_rate_rad_s=[.001,0.,0.],initial_state_basis='Synthetic terminal docking with estimated initial LM roll rate',asa_gyro_calibration={},
        rcs=timed_rcs_configuration(props['com_station_m'],True),
        rigid_body=dict(inertia_kg_m2=props['inertia_kg_m2'],external_body_torque_nm=[0.,0.,0.],thrust_lever_body_m=[0.,0.,0.],provenance='1968 nominal full descent LM inertia')))
    epoch=cm.lib.cpu_cycles()/float(cm.hz);a.seconds=epoch;b.elapsed=epoch;a.navigation.seconds=epoch
    a.navigation.consume(0o12,cm.status()['channel12'])
    plant=CmLmDocking(a,b,DockingJoint(joint_configuration()),'Synthetic common lunar inertial frame')
    a.sequence=last[0]['sequence'];a.last_cycle=last[0]['cycle'];plant.lm_sequence=last[1]['sequence'];plant.lm_last_cycle=last[1]['cycle']
    link=CmLmFlightLink(cm,lm,plant,ags=ags,navigation=True)
    for text in ('V49E','V25E+00000E+00000E+00000E','P','P'):keys(text)
    advance(30.)
    initial=a.velocity[:];burn=a.rcs.burned
    cm.lib.cpu_input(0o31,0o37777&~0o100);advance(.8)
    cm.lib.cpu_input(0o31,0o37777);advance(1.)
    checks=dict(original_cm_translation=.08<a.velocity[0]-initial[0]<.18 and a.rcs.burned>burn)
    samples=[]
    for _ in range(60):
        advance(1.)
        samples.append(dict(seconds=b.seconds,phase=plant.joint.phase,angles_deg=[math.degrees(v) for v in gimbal_angles(b.attitude,b.stable)],rate_deg_s=[math.degrees(v) for v in b.rate],fuel_kg=b.rcs.fuel,separation_m=math.dist(a.position,b.position)))
        if plant.joint.phase=='captured' and a.seconds-plant.joint.events[0]['seconds']>=1:plant.joint.command_retract(a.seconds)
        if plant.joint.phase=='hard_docked':break
    checks.update(physical_hard_dock=plant.joint.phase=='hard_docked' and all(plant.joint.ring_latches),
        lm_hold=max(abs(math.degrees(v)) for v in gimbal_angles(b.attitude,b.stable))<1.5,
        lm_rcs_active=b.rcs.burned>0,healthy_link=link.fault is None,
        original_alignment_valid=lm.status()['pgns_initialization']['reference_matrix_valid']==1,
        physical_cdus=lm.status()['sensors']['cdu']==[v%32768 for v in link.counts])
    departed=None
    if plant.joint.phase=='hard_docked' and departure:
        from types import SimpleNamespace
        from cm_post_docking_departure import execute
        departed=execute(cm,SimpleNamespace(cm=a,target=b,joint=plant.joint,link=link),advance)
        checks['extended_departure']=departed['passed']
    elif plant.joint.phase=='hard_docked':
        plant.joint.release(a.seconds);cm.lib.cpu_input(0o31,0o37777&~0o200);advance(1.)
        cm.lib.cpu_input(0o31,0o37777);advance(5.)
    checks['original_cm_undocking']=plant.joint.phase=='released' and math.dist(a.position,b.position)>5.3
    return dict(**({'departure':departed} if departure else {}),passed=all(checks.values()),checks=checks,samples=samples,cm=a.snapshot(),lm=b.snapshot(),joint=plant.joint.snapshot(),link=link.snapshot(),source_sha256=source,
        original_guided_rendezvous=False,historical_flight_validated=False,
        limitations=['Synthetic terminal initial state and P51 sightings','1968 nominal descent LM and fixed inertia','Engineering initial roll perturbation, port geometry and joint response','No orbital rendezvous or historical flight qualification'])

if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    result=run();args.output.write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
    print(json.dumps(dict(passed=result['passed'],checks=result['checks'])));raise SystemExit(not result['passed'])

"""Real-engine paired-adapter acceptance with synthetic contact initialization.

Original programs remain in their boot/standby state. Approach velocity and
vehicle parameters are synthetic; no original-guided rendezvous is asserted.
No original program memory or instruction pointer is modified.
"""
import argparse,json,math
from pathlib import Path
from isolated_agc import IsolatedAgc
from csm_control_acceptance import configuration
from csm_rcs_vehicle import CsmRcsVehicle
from lunar_environment import LunarEnvironment,MU,RADIUS
from spacecraft_docking import DockingJoint,configuration as joint_configuration
from cm_lm_docking import CmLmDocking
from cm_lm_flight_link import CmLmFlightLink

def run(cm=None,lm=None,steps=1100,ags=None,third_body_ephemeris=None):
    if cm is None and lm is None:
        cm=IsolatedAgc('Artemis072')
        try:
            lm=IsolatedAgc('Luminary210')
            try:
                ags=IsolatedAgc('FP8')
                try:return run(cm,lm,steps,ags,third_body_ephemeris)
                finally:ags.close()
            finally:lm.close()
        finally:cm.close()
    if cm is None or lm is None:raise ValueError('Both adapters must be supplied together')
    cm.command(dict(command='wire_enable'));lm.command(dict(command='wire_enable'))
    last=[dict(sequence=0,cycle=-1),dict(sequence=0,cycle=-1)]
    for _ in range(6000):
        cm.advance(.02,ceil_boundary=True)
        if getattr(cm,'bridge',None) is None:lm.advance(.02,ceil_boundary=True)
        else:lm.sequence=cm.sequence
        if ags is not None:ags.advance(.02,ceil_boundary=True)
        for index,computer in enumerate((cm,lm)):
            rows=computer.command(dict(command='wire_drain'))['frames']
            if rows:last[index]=rows[-1]
    c=configuration();c.update(mu_m3_s2=MU,radius_m=RADIUS,gravity=None,
        position_m=[-5.309,0.,2000000.],velocity_m_s=[.1,0.,0.])
    if third_body_ephemeris is not None:c['third_body_ephemeris']=third_body_ephemeris
    a=CsmRcsVehicle(c)
    radar=json.loads((Path(__file__).parent/'scenarios/radar-antenna-control-bench.json').read_text())['radar']
    radar['rendezvous_acquisition']['gimbal']['initial_angles_deg']=[1,1]
    from antenna_gimbal import AntennaGimbal
    radar['rendezvous_acquisition']['boresight_body']=AntennaGimbal(radar['rendezvous_acquisition']['gimbal']).direction()
    b=LunarEnvironment(dict(**({'third_body_ephemeris':third_body_ephemeris} if third_body_ephemeris is not None else {}),dry_mass_kg=5000.,fuel_kg=0.,position_m=[0.,0.,2000000.],
        velocity_m_s=[0.,0.,0.],initial_state_basis='Synthetic lunar contact test, not flight navigation',
        radar=dict(target_position_m=[0,0,2000000.],target_motion='external',target_boresight_inertial=[1,0,0],rendezvous_acquisition=radar['rendezvous_acquisition']),
        asa_gyro_calibration={},rigid_body=dict(inertia_kg_m2=[[10000.,0.,0.],[0.,20000.,0.],[0.,0.,30000.]],
        external_body_torque_nm=[0.,0.,0.],thrust_lever_body_m=[0.,0.,0.],provenance='Synthetic adapter acceptance inertia')))
    # Establish a fresh physical initial epoch after unconnected electronics
    # warmup. This does not change an already propagated vehicle trajectory.
    epoch=cm.lib.cpu_cycles()/float(cm.hz);a.seconds=epoch;b.elapsed=epoch;a.navigation.seconds=epoch
    a.navigation.consume(0o12,cm.status()['channel12'])
    p=CmLmDocking(a,b,DockingJoint(joint_configuration()),'Synthetic common lunar inertial frame at electronics-warmup epoch')
    a.sequence=last[0]['sequence'];a.last_cycle=last[0]['cycle']
    p.lm_sequence=last[1]['sequence'];p.lm_last_cycle=last[1]['cycle']
    link=CmLmFlightLink(cm,lm,p,ags=ags,navigation=True,cm_radar_target=dict(location_body_m=[0,0,0],boresight_body=[1,0,0],provenance='Synthetic CM-center radar target; not antenna calibration'));samples=[];hard=False
    try:
        for n in range(steps):
            link.step()
            if p.joint.phase=='captured' and a.seconds-epoch>1:p.joint.command_retract(a.seconds)
            if p.joint.phase=='hard_docked':
                hard=True
                if a.seconds-epoch>20:p.joint.release(a.seconds)
            if n%50==0:samples.append(dict(seconds=a.seconds,phase=p.joint.phase,cm_position=a.position[:],lm_position=b.position[:],pipa=list(b.snapshot()['pipa_pulses'])))
        checks=dict(resolver_feedback=any(b.radar.acquisition.control.total),live_cm_radar=abs(b.radar.external_seconds-(a.seconds-.02))<2/float(cm.hz),shared_epoch=abs(a.seconds-b.seconds)<1e-8,hard_dock_reached=hard,
                    released=p.joint.phase=='released',complete_boundaries=link.boundaries==steps,
                    sensors_changed=any(b.snapshot()['pipa_pulses']),healthy_link=link.fault is None)
        ags_state=ags.status() if ags is not None else cm.bridge.states['AGS']['state']
        ags_result={key:ags_state[key] for key in ('cycles','pc','a','q','index','overflow','halt','ports')}
        return dict(ags=ags_result,passed=all(checks.values()),checks=checks,link=link.snapshot(),samples=samples,
                    cm=a.snapshot(),lm=b.snapshot(),joint=p.joint.snapshot(),
                    original_guided_rendezvous=False,historical_flight_validated=False)
    except Exception as e:return dict(passed=False,error=str(e),link=link.snapshot(),samples=samples)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);args=p.parse_args()
    result=run();args.output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k in ('passed','checks','error','link')}));raise SystemExit(not result['passed'])

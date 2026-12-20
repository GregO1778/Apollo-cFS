"""Continuous initialized FP8/LM CES abort with estimated spacecraft interfaces.

Starts the plant once after original navigation/alignment. Every later handoff
retains the same computers, physical state, clocks, fuel and sensor counters.
"""
import copy,json,math
from pathlib import Path
from ags_qualified_initialization import Session,ASA_CHANNELS
from ags_atca import estimate as atca
from ags_staging_faults import CASES as EDS_CASES,configure as eds_configuration,outcomes as eds_outcomes
from ags_ces_contacts import feedback
from lm_flight_services import estimate as services
from lm_control_data import rcs_configuration
from lunar_environment import LunarEnvironment
from reference_frames import AttitudeCduLink
from v47_orbit_reference import propagate
from agc_state_units import decode_arithmetic


FEEDBACK_CASES={'ces-feedback-'+name+'-'+suffix:(name,polarity) for name in ('followup','auto','dps_on','abort','abort_stage') for suffix,polarity in (('on','stuck_asserted'),('off','stuck_deasserted'))}
FEEDBACK_CASES.update({'ces-feedback-on':('aps_on','stuck_asserted'),'ces-feedback-off':('aps_on','stuck_deasserted')})

def clock_continuity(start,end,epoch,duration):
    from fractions import Fraction
    # yaAGS aea_engine.c InstructionTiming: longest shift is 13+3*31=106
    # oscillator ticks; cpu_step completes an instruction crossing the boundary.
    rates={'LM':Fraction(1024000,12),'AGS':Fraction(1024000)};limits={'LM':1,'AGS':106}
    rows={}
    for name,rate in rates.items():
        a=Fraction(start[name])-Fraction(str(epoch))*rate
        b=Fraction(end[name])-(Fraction(str(epoch))+Fraction(str(duration)))*rate
        rows[name]=dict(start_cycles=start[name],end_cycles=end[name],start_excess_cycles=float(a),end_excess_cycles=float(b),maximum_instruction_ticks=limits[name],passed=0<=a<=limits[name] and 0<=b<=limits[name] and abs(b-a)<=limits[name])
    return dict(passed=all(r['passed'] for r in rows.values()),computers=rows)


def configuration(initialization,epoch,*,orbital=False,dps=False):
    root=Path(__file__).resolve().parent
    config=json.loads((root/'scenarios/retained-ascent-bench.json').read_text())
    config['main_engine_direction_body']=[1,0,0];config['armed']=True;config['fuel_kg']=200.;config['descent_engine']['response_s']=0.
    config['ascent_engine']['command_acquisition']='maintained_on'
    config['staging_sequence']=json.loads((root/'scenarios/lm-timed-staging-bench.json').read_text())['staging_sequence']
    config['ces_sequence']=dict(powered=True,abort_delay_s=.04,require_ags_engine_on=True,provenance='Estimated bench CES delay')
    config['flight_services']=services();config['ags_atca']=atca();config['ags_atca']['mode_control']='auto';config['ags_atca']['translation_control']=True
    if orbital:
        from lm_control_data import MASS_POINTS
        config['fuel_kg']=MASS_POINTS['ascent'][-1][1]-MASS_POINTS['ascent'][0][1]
        gas=config['flight_services']['pressurization'];gas['helium_kg']=1.2*(gas['initial_gas_kg']+config['fuel_kg']*gas['gas_per_propellant_kg'])
        config['flight_services']['provenance']+='; estimated helium capacity for full nominal ascent load plus 20 percent reserve'
    if dps:
        config['attached_stage']['fuel_kg']=50.
        config['main_engine_control']='selected'
        config['descent_engine']['manual_throttle_fraction']=.5
        config['descent_engine']['provenance']+='; estimated crew manual throttle at 50 percent with AGS on/off control'
    config['rcs']=rcs_configuration([6.3,0,0]);config['asa_gyro_calibration']={}
    def diag(x):return [[x if i==j else 0. for j in range(3)] for i in range(3)]
    dry=config['dry_mass_kg'];stage=config['attached_stage']['dry_mass_kg'];mass=dry+config['fuel_kg']+config['rcs']['fuel_kg']
    config['attached_stage']['rigid_separation']=dict(retained_inertia_kg_m2=diag(mass),released_inertia_kg_m2=diag(stage+config['attached_stage']['fuel_kg']),com_separation_body_m=[0,0,0],application_point_body_m=[0,0,0],provenance='Coincident material centers; explicit engineering estimate')
    config['rigid_body']=dict(inertia_kg_m2=diag(mass+stage+config['attached_stage']['fuel_kg']),external_body_torque_nm=[0,0,0],thrust_lever_body_m=[0,0,0],provenance='Estimated distributed inertia')
    config['mass_properties']=dict(retained_dry_inertia_kg_m2=diag(dry),main_fuel_inertia_per_kg_m2=diag(1),rcs_fuel_inertia_per_kg_m2=diag(1),stage_dry_inertia_kg_m2=diag(stage),stage_fuel_inertia_per_kg_m2=diag(1),provenance='Estimated distributed depletion')
    initial=initialization['configuration']['computers']['LM']['states']['LM']
    y=propagate(initial['position_m']+initial['velocity_m_s'],epoch)
    words=initialization['initialization']['final_computers']['LM']['state']['pgns_initialization']['reference_matrix']
    rotation=[[decode_arithmetic(words[6*i+2*j:6*i+2*j+2],2) for j in range(3)] for i in range(3)]
    state=[sum(rotation[i][j]*y[k+j] for j in range(3)) for k in (0,3) for i in range(3)]
    config.update(position_m=state[:3],velocity_m_s=state[3:],initial_state_basis='Independent synthetic two-body propagation to attachment epoch, rotated by original P51 REFSMMAT; engineering gravity envelope documented in initialization')
    return config


def execute(session,initialization,duration=20,case='nominal',return_pgns=False,*,orbital=False,recovery=None,guidance_voltage=None,healthy_return=False):
    from ags_combined_faults import CombinedFault,CASES as COMBINED_CASES
    from ags_operating_recovery import OperatingCase,CASES as OPERATING_CASES
    from ags_translation_recovery import TranslationCase,CASES as TRANSLATION_CASES
    from ags_multiaxis_recovery import MultiaxisCase,CASES as MULTIAXIS_CASES
    from ags_rotation_recovery import RotationCase,CASES as ROTATION_CASES
    from ags_coupled_recovery import CoupledCase,CASES as COUPLED_CASES
    from ags_group_recovery import GroupRecoveryCase,CASES as GROUP_CASES
    group_recovery=case in GROUP_CASES
    coupled=case in COUPLED_CASES
    rotation=case in ROTATION_CASES
    multiaxis=case in MULTIAXIS_CASES
    translation=case in TRANSLATION_CASES
    operating=case in OPERATING_CASES
    combined=GroupRecoveryCase(case) if group_recovery else CoupledCase(case) if coupled else RotationCase(case) if rotation else MultiaxisCase(case) if multiaxis else TranslationCase(case) if translation else OperatingCase(case) if operating else CombinedFault(case) if case in COMBINED_CASES else None
    if combined:
        if duration!=(32 if multiaxis or rotation or coupled or group_recovery else 20) or not return_pgns or orbital or recovery is not None:raise ValueError('Combined qualification requires its complete scheduled duration and disarmed PGNS return')
        case=combined.base
    if type(healthy_return) is not bool or healthy_return and not (orbital and return_pgns):
        raise ValueError('Healthy orbital return requires an explicit orbital handback')
    failed_pgns=orbital and not healthy_return
    returned_at=None
    if type(orbital) is not bool or orbital and ((return_pgns and not healthy_return) or case!='nominal' or duration<60):raise ValueError('Orbital abort requires failed PGNS, nominal backup circuits, at least 60 seconds and no unaligned PGNS return')
    if type(return_pgns) is not bool or return_pgns and duration<20:raise ValueError('PGNS return requires complete 20 second handoff')
    if case not in ('ces-feedback-on','ces-feedback-off','rcs-output-on','rcs-output-off','rcs-group-isolated','rcs-all-isolated','aps-on-open','aps-off-asserted','aps-off-open','aps-on-asserted','mode-stuck-auto','mode-stuck-attitude-hold','ces-interrupted-cancelled','ces-delay-open','ces-fire-open','ces-delay-bypass','guidance-power-loss','atca-unpowered','atca-failed','atca-power-interrupted','nominal','no-ullage','failed-ascent-power','ces-power-interrupted','failed-transfer','failed-pressurization','ces-unpowered','pressure-loss-after-ignition') and case not in EDS_CASES and case not in FEEDBACK_CASES:raise ValueError('Known abort case required')
    if not initialization['passed']:raise ValueError('Verified FP8 initialization required before abort')
    if recovery is not None and (not callable(recovery) or case!='nominal' or orbital or return_pgns or duration<30):raise ValueError('Recovery needs a nominal retained AGS coast of at least thirty seconds')
    mode=session.mode(10000,16384)
    epoch=session.sequence/50;config=configuration(initialization,epoch,orbital=orbital,dps=case in FEEDBACK_CASES and FEEDBACK_CASES[case][0]=='dps_on')
    if case=='failed-ascent-power':config['flight_services']['supplies']['ascent']['powered']=False
    if case=='failed-transfer':config['flight_services']['transfer_failed']=True
    if case=='failed-pressurization':config['flight_services']['pressurization']['failed']=True
    if case=='ces-unpowered':config['ces_sequence']['powered']=False
    if case in EDS_CASES:config=eds_configuration(config,case)
    if case=='atca-unpowered':config['ags_atca']['powered']=False
    if case=='atca-failed':config['ags_atca']['failed']=True
    if case.startswith('ces-') and case in ('ces-delay-open','ces-fire-open','ces-delay-bypass'):
        config['ces_sequence']['faults']={case.removeprefix('ces-').replace('-','_'):True}
        config['ces_sequence']['provenance']+='; explicit engineering relay fault '+case
    if case in ('mode-stuck-auto','mode-stuck-attitude-hold'):config['ags_atca']['mode_fault']=case.removeprefix('mode-').replace('-','_')
    if case.startswith('aps-'):
        config['ascent_engine']['command_faults']={('on' if case in ('aps-on-open','aps-on-asserted') else 'off'):('stuck_deasserted' if case.endswith('open') else 'stuck_asserted')}
        config['ascent_engine']['provenance']+='; estimated downstream command contact fault '+case
        if case in ('aps-off-open','aps-on-asserted'):config['ags_atca']['mode_fault']='stuck_auto'
    if guidance_voltage is not None:config['flight_services']['guidance_voltage']=copy.deepcopy(guidance_voltage)
    plant=LunarEnvironment(config)
    session.freefall=False;attitude=AttitudeCduLink(maximum_pulses_per_slice=64);trace=[];commands=[]
    def state(name):
        if session.bridge:return copy.deepcopy(session.bridge.states[name]['state'])
        return session.computers[name].status()
    def pipa(axis,count):
        if session.bridge:
            while count:
                batch=max(-1000,min(1000,count));session.bridge.command('LM','pipa_batch',0o37+axis,batch);count-=batch
        else:
            for _ in range(abs(count)):
                if session.computers['LM'].lib.cpu_pulse(0o37+axis,0 if count>=0 else 2):raise ValueError('PIPA rejected')
    start_cycles={name:state(name)['cycles'] for name in ('LM','AGS')}
    off_fault_seen=None;fault_disarmed=None;rcs_contact_trace=[];rcs_saved_contact=None;feedback_faults=None;feedback_trace=[]
    atca_lost_at=None;atca_restored_at=None
    ces_interrupted_at=None;ces_restored_at=None;on_seen=False;automatic_cutoff=None;pressure_loss_at=None;pressure_inhibition_at=None
    for i in range(round(duration*50)):
        lm=state('LM');ags=state('AGS')
        abort_stage_tick=500 if case in FEEDBACK_CASES and FEEDBACK_CASES[case][0]=='dps_on' else 50
        if i in (0,abort_stage_tick):
            channel=lm['channel30']|0o1000
            if failed_pgns:channel=(channel|(1<<8))&~((1<<11)|(1<<12)) # Failed IMU/CDU contacts, IMU not operating
            channel &= ~4 # crew engine arm
            if case in FEEDBACK_CASES and FEEDBACK_CASES[case][0]=='dps_on':channel |= 0o20 # explicit crew manual throttle
            if i==abort_stage_tick:channel &= ~0o10 # crew ABORT STAGE
            session.command('LM','input',0o30,channel);lm=state('LM')
            commands.append(dict(seconds=i/50,channel30=channel))
        if case in FEEDBACK_CASES and FEEDBACK_CASES[case][0]=='abort' and i in (400,450):
            contact=(lm['channel30']&~1) if i==400 else (lm['channel30']|1)
            session.command('LM','input',0o30,contact);lm=state('LM')
            commands.append(dict(seconds=i/50,event='crew_abort_contact',asserted=i==400,channel30=contact))
        if case in FEEDBACK_CASES and FEEDBACK_CASES[case][0]=='dps_on' and i==50:
            session.command('LM','input',0o30,lm['channel30']&~1);lm=state('LM')
            commands.append(dict(seconds=i/50,event='crew_dps_abort',channel30=lm['channel30']))
        # Scripted crew cancellation: eight seconds without ullage, ten seconds
        # for a power failure (after the original ignition request).
        # A no-ullage or unavailable-power test must not continue an automatic
        # orbital steering maneuver while awaiting the later DEDA entry.
        # ATT HOLD is a real CES/ATCA mode contact, not a state or output reset.
        if not orbital and i==({'no-ullage':400,'failed-ascent-power':500,'failed-transfer':500,'failed-pressurization':500,'ces-unpowered':500,'ces-interrupted-cancelled':500,'ces-delay-open':500,'ces-fire-open':500,'pressure-loss-after-ignition':500}.get(case,500 if case in EDS_CASES else 600)):
            plant.ags_atca.config['mode_control']='attitude_hold'
            commands.append(dict(seconds=i/50,event='crew_ags_attitude_hold',reason='failed ignition cancellation' if case in ('no-ullage','failed-ascent-power','failed-transfer','failed-pressurization','ces-unpowered') else 'scheduled short-bench cutoff'))
        if case in ('mode-stuck-auto','aps-on-asserted') and i==600:
            session.command('LM','input',0o30,lm['channel30']|4);lm=state('LM')
            commands.append(dict(seconds=plant.elapsed,event='crew_disarms_stuck_auto',channel30=lm['channel30'],ags_ports=ags['ports'][:]))
        transfer_due = i==(1500 if multiaxis or rotation or coupled or group_recovery else 900)
        if healthy_return:
            transfer_due=(returned_at is None and automatic_cutoff is not None
                          and i/50>=automatic_cutoff+10 and not plant.engine
                          and not plant.ascent_engine.maintained_on and session.memory(0o400)==0
                          and lm['pgns_initialization']['reference_matrix_valid']==1)
        if return_pgns and transfer_due:
            returned_at=i/50
            # Crew releases ABORT STAGE and disarms before returning guidance.
            channel=(lm['channel30']|0o14)&~0o1000
            if case in FEEDBACK_CASES and FEEDBACK_CASES[case][0]=='dps_on':channel |= 1
            session.command('LM','input',0o30,channel);lm=state('LM')
            commands.append(dict(seconds=i/50,channel30=channel,event='crew_return_pgns'))
        if not orbital and not (combined and case.startswith('aps-')) and i in (600,655):session.command('AGS','input',5,0o757777 if i==600 else 0o777777)
        if not orbital and not (combined and case.startswith('aps-')) and i==710:session.command('AGS','deda_buffer',0o400,0)
        if i in (0,600):
            thc=lm['input31']
            session.command('LM','input',0o31,(thc&~0o100) if i==0 and case!='no-ullage' else (thc|0o100));lm=state('LM')
        if case in ('ces-power-interrupted','ces-interrupted-cancelled') and ces_interrupted_at is not None and ces_restored_at is None and plant.elapsed>=ces_interrupted_at+.2-1e-10:
            plant.ces_power(True);ces_restored_at=plant.elapsed
        if case=='atca-power-interrupted' and atca_lost_at is not None and atca_restored_at is None and plant.elapsed>=atca_lost_at+.4-1e-10:
            plant.atca_power(True);atca_restored_at=plant.elapsed;commands.append(dict(seconds=plant.elapsed,event='restore_atca_power'))
        if case=='aps-off-open' and off_fault_seen is not None and fault_disarmed is None:
            session.command('LM','input',0o30,lm['channel30']|4);lm=state('LM');fault_disarmed=plant.elapsed
            commands.append(dict(seconds=plant.elapsed,event='crew_disarms_failed_off_contact',channel30=lm['channel30'],ags_ports=ags['ports'][:]))
        if case in ('rcs-output-on','rcs-output-off') and i==380:
            faults={('stuck_on' if case=='rcs-output-on' else 'stuck_off'):[2,0]}
            plant.ags_atca.set_output_faults(faults,plant.elapsed)
            commands.append(dict(seconds=plant.elapsed,event='inject_atca_output_contact',faults=faults,basis='Estimated powered output contact; not a mechanically stuck valve'))
        if case.startswith('rcs-') and i in (400,920 if case in ('rcs-output-on','rcs-output-off') else 420):
            if i==400:
                rcs_saved_contact=lm['channel32']
                # Explicit crew isolation during the existing original-controlled burn.
                mask=255 if case=='rcs-all-isolated' else 1
                contact=rcs_saved_contact&~mask
            else:contact=rcs_saved_contact
            session.command('LM','input',0o32,contact);lm=state('LM')
            commands.append(dict(seconds=plant.elapsed,event='crew_rcs_isolate' if i==400 else 'crew_rcs_restore',channel32=contact,prior_channel32=rcs_saved_contact))
        if combined:
            combined.before(i,plant,session,lm,commands)
            lm=state('LM');feedback_faults=combined.feedback_faults
        signal=plant.step(.02,ags['ports'][16],dict(lm,ags_ports=ags['ports']))
        if case.startswith('rcs-') and (398<=i<=430 or case in ('rcs-output-on','rcs-output-off')):
            rcs_contact_trace.append(dict(**({'input30':lm['channel30']} if case in ('rcs-output-on','rcs-output-off') else {}),seconds=plant.elapsed,input32=lm['channel32'],ags_ports=ags['ports'][:],atca=plant.ags_atca.snapshot(),rcs=plant.rcs.snapshot()))
        if case=='aps-off-open' and off_fault_seen is None and plant.ascent_engine.force>0 and not ags['ports'][16]&0o1000:
            off_fault_seen=plant.elapsed;commands.append(dict(seconds=plant.elapsed,event='off_contact_failed_to_cutoff',ascent_engine=plant.ascent_engine.snapshot(),ags_ports=ags['ports'][:]))
        if case=='atca-power-interrupted' and atca_lost_at is None and plant.ascent_engine.burned>0:
            atca_lost_at=plant.elapsed;plant.atca_power(False);commands.append(dict(seconds=plant.elapsed,event='interrupt_atca_after_ignition'))
        if case in ('ces-power-interrupted','ces-interrupted-cancelled') and ces_interrupted_at is None and plant.ces_sequence.abort_latched and not plant.ces_sequence.fired:
            ces_interrupted_at=plant.elapsed;plant.ces_power(False)
            if case=='ces-interrupted-cancelled':
                session.command('LM','input',0o30,lm['channel30']|0o10);lm=state('LM')
                commands.append(dict(seconds=plant.elapsed,event='crew_releases_abort_during_ces_outage',channel30=lm['channel30'],observed_ags_ports=ags['ports'][:]))
        if case=='pressure-loss-after-ignition':
            if pressure_loss_at is None and plant.ascent_engine.burned>0:
                pressure_loss_at=plant.elapsed
                # Explicit internal leak estimate: gas remains aboard, but is
                # unavailable to pressurize propellant. No inventory is reset.
                plant.flight_services.config['pressurization']['leak_kg_s']=1.
                commands.append(dict(seconds=plant.elapsed,event='inject_internal_helium_leak',leak_kg_s=1.,basis='Engineering fault injection after observed physical ignition'))
            elif pressure_loss_at is not None and not plant.flight_services.aps_ready and not signal['engine_on'] and not ags['ports'][16]&0o2000 and ags['ports'][16]&0o1000:
                if pressure_inhibition_at is None:pressure_inhibition_at=plant.elapsed
        angles=ags['angle_inputs'] if session.bridge else ags['input_ports'][:3]
        cdu=lm['cdu'] if session.bridge else lm['sensors']['cdu']
        # The explicit failed-PGNS case has no valid CDU/PIPA source. ASA stays live.
        changes=[0,0,0] if failed_pgns else attitude.plan(plant.attitude,plant.stable,dict(channel12=lm['channel12'],cdu=cdu),dict(angle_inputs=angles),plant.elapsed)
        for axis,count in enumerate(changes):
            if count:
                for _ in range(abs(count)):
                    if session.bridge:session.bridge.command('LM','pulse',0o32+axis,0o21 if count>0 else 0o23)
                    elif session.computers['LM'].lib.cpu_pulse(0o32+axis,0o21 if count>0 else 0o23):raise ValueError('CDU rejected')
                session.command('AGS','ags_packet',(1,0,2)[axis],count&0o777777)
        attitude.commit(changes)
        if not failed_pgns:
            for axis,count in enumerate(signal['pipa']):pipa(axis,count)
        for ch,count in zip((0o14,0o15,0o16),signal['asa']):
            if count:session.command('AGS','ags_packet',ch,count&0o777777)
        for ch,count in zip((0o13,0o11,0o12),signal['asa_gyro']):
            if not 0<=count<4096:raise ValueError('ASA gyro overflow')
            session.command('AGS','ags_packet',ch,count)
        if case in FEEDBACK_CASES and i==(450 if FEEDBACK_CASES[case][0]=='dps_on' else 380):
            feedback_faults={FEEDBACK_CASES[case][0]:FEEDBACK_CASES[case][1]}
            commands.append(dict(seconds=i/50,event='inject_ces_feedback_contact',faults=feedback_faults,basis='Estimated receiving contact; physical engine truth unchanged'))
        prior=ags['discrete_inputs'] if session.bridge else ags['input_ports'][4]
        value=feedback(prior,lm,signal['engine_on'],plant.propulsion_detached,plant.ags_atca.mode,feedback_faults)
        if value!=prior:session.command('AGS','input',4,value)
        session.advance(.02)
        if case in FEEDBACK_CASES or combined:
            observed=state('AGS')
            feedback_trace.append(dict(seconds=plant.elapsed,prior=prior,lm={k:lm[k] for k in ('channel30','input31')},physical_engine_on=signal['engine_on'],ascent=plant.propulsion_detached,mode=plant.ags_atca.mode,faults=copy.deepcopy(feedback_faults),delivered=value,observed=observed['discrete_inputs'] if session.bridge else observed['input_ports'][4]))
        if combined:combined.record(plant,lm,ags,feedback_trace[-1])
        if recovery is not None and plant.elapsed>=30 and not plant.engine and max(abs(x) for x in plant.rate)<.02:
            from reference_frames import gimbal_angles
            if abs(gimbal_angles(plant.attitude,plant.stable)[2])<.7:
                return recovery(session,plant,initialization,epoch,trace)
        if case=='guidance-power-loss' and plant.ascent_engine.burned>0:
            from ags_guidance_loss import execute as coast
            return coast(session,plant,epoch,start_cycles,commands,trace)
        if i%10==9:
            row=dict(seconds=plant.elapsed,vehicle=plant.snapshot(),ags_ports=state('AGS')['ports'])
            if case.startswith('rcs-'):row['input32']=lm['channel32']
            if case.startswith('aps-'):
                row['actuator_ags_input']=ags['ports'][16];row['actuator_lm_input']={k:lm[k] for k in ('channel30','channel11')}
            if case.startswith(('mode-stuck-','aps-')):
                observed=state('AGS');row['ags_discrete_inputs']=observed['discrete_inputs'] if session.bridge else observed['input_ports'][4]
                row['lm_channel30']=state('LM')['channel30']
            if orbital:
                from ags_orbit_acceptance import TARGET_ADDRESSES,on
                row['target_words']={k:session.memory(a) for k,a in TARGET_ADDRESSES.items()}
                if on_seen and not on(row) and automatic_cutoff is None:automatic_cutoff=(i+1)/50
                on_seen |= on(row)
            trace.append(row)
            if orbital and automatic_cutoff is not None and (i+1)/50-automatic_cutoff>=15:
                duration=(i+1)/50;break
    if recovery is not None:raise ValueError('Original-controlled coast did not reach the recovery envelope: '+str(dict(rate=plant.rate,attitude=plant.attitude,rcs_fuel=plant.rcs.fuel,atca=plant.ags_atca.snapshot())))
    final=plant.snapshot()
    ignition=any(not x['ags_ports'][16]&0o2000 and x['ags_ports'][16]&0o1000 for x in trace)
    if case=='ces-interrupted-cancelled':
        ignition |= any(not e['observed_ags_ports'][16]&0o2000 and e['observed_ags_ports'][16]&0o1000 for e in commands if 'observed_ags_ports' in e)
    nominal=(case in FEEDBACK_CASES and case not in ('ces-feedback-followup-on','ces-feedback-auto-off','ces-feedback-abort_stage-off')) or case in ('ces-feedback-on','ces-feedback-off','rcs-output-on','rcs-output-off','rcs-group-isolated','rcs-all-isolated','aps-off-open','aps-on-asserted','mode-stuck-auto','ces-delay-bypass','nominal','ces-power-interrupted','pressure-loss-after-ignition','atca-power-interrupted')
    staged=nominal or case in ('failed-pressurization','aps-on-open','aps-off-asserted')
    expected_eds=eds_outcomes(config['staging_sequence']['channels']) if case in EDS_CASES else None
    if expected_eds:staged=nominal=expected_eds['released']
    checks=dict(staged=len(final['stage_events'])==int(staged),powered=(final['ascent_engine']['burned_kg']>0)==nominal,
                supply_transferred=final['flight_services']['descent_disconnected']==(expected_eds['descent_disconnected'] if expected_eds else staged),
                original_ignition=ignition==(case not in ('ces-feedback-followup-on','ces-feedback-auto-off','ces-feedback-abort_stage-off','no-ullage','atca-unpowered','atca-failed','mode-stuck-attitude-hold')),
                crew_hold_readback=session.memory(0o400)==0,
                cutoff=final['ascent_engine']['average_thrust_n']==0 and not final['ascent_engine']['maintained_on'],
                continuous_clock=abs(session.sequence/50-epoch-duration)<1e-8)
    if expected_eds:
        sequence=final['staging_sequence'];events=sequence['events'];fires=[e['seconds'] for e in final['ces_sequence']['events'] if e['event']=='ces_stage_fire']
        checks['eds_deadface_matches_available_actuators']=sequence['deadfaced']==expected_eds['deadfaced']
        checks['eds_faults_preserved']=sequence['configuration']==config['staging_sequence']
        checks['no_unpowered_firing']=all(e.get('channel') not in EDS_CASES[case]['unpowered'] for e in events)
        checks['single_original_ces_fire']=len(fires)==1
        checks['physical_cut_removes_departed_feed']=not staged or final['flight_services']['descent_disconnected']
        if staged:
            checks['redundant_relay_timing']=bool(fires) and abs(final['stage_events'][0]['seconds']-fires[0]-expected_eds['earliest_release_delay_s'])<1e-8
        else:
            checks['failed_release_preserves_inventory']=final['fuel_kg']==config['fuel_kg'] and final['released_body'] is None and not final['stage_events']
    if case=='aps-off-open' and not combined:
        checks['off_fault_observed_before_disarm']=off_fault_seen is not None and fault_disarmed is not None and fault_disarmed>=off_fault_seen
    if case.startswith('mode-stuck-'):
        checks['mode_fault_retained']=plant.ags_atca.mode==('auto' if case=='mode-stuck-auto' else 'attitude_hold') and plant.ags_atca.config['mode_control']=='attitude_hold'
    if case.startswith('atca-'):
        checks['guidance_power_retained']=all(x['vehicle']['flight_services']['guidance_power_available'] for x in trace)
        if case=='atca-power-interrupted':
            checks['atca_interrupted_after_powered_ascent']=atca_lost_at is not None and atca_restored_at is not None and abs(atca_restored_at-atca_lost_at-.4)<1e-8
            off=[x for x in trace if atca_lost_at is not None and atca_lost_at<x['seconds']<atca_restored_at]
            checks['atca_unpowered_outputs_zero']=bool(off) and all(x['vehicle']['ags_atca']['jet_words']==[0,0] for x in off)
        else:checks['unavailable_atca_outputs_zero']=all(x['vehicle']['ags_atca']['jet_words']==[0,0] for x in trace if x['seconds']<18)
    if case=='ces-interrupted-cancelled':
        checks['cancelled_while_relay_unpowered']=ces_interrupted_at is not None and ces_restored_at is not None and plant.ces_sequence.deadline is None
        checks['shutdown_remains_latched_without_fire']=plant.ces_sequence.abort_latched and not plant.ces_sequence.fired
    if case=='ces-power-interrupted':
        checks['ces_supply_interrupted_and_restored']=ces_interrupted_at is not None and ces_restored_at is not None
        fires=[e['seconds'] for e in final['ces_sequence']['events'] if e['event']=='ces_stage_fire']
        checks['full_delay_after_recovery']=len(fires)==1 and ces_restored_at is not None and fires[0]>=ces_restored_at+config['ces_sequence']['abort_delay_s']-1e-10
    if case=='pressure-loss-after-ignition':
        service=final['flight_services']
        checks['pressure_failed_after_actual_ignition']=pressure_loss_at is not None and pressure_inhibition_at is not None and pressure_inhibition_at>pressure_loss_at
        checks['pressure_loss_inhibited_requested_thrust']=pressure_inhibition_at is not None and pressure_inhibition_at<10
        checks['finite_internal_helium_inventory']=abs(service['helium_storage_kg']+service['helium_tanks_kg']+service['helium_internal_leak_kg']-config['flight_services']['pressurization']['helium_kg'])<1e-10
        checks['pressure_remains_unavailable']=not service['aps_pressurized'] and service['helium_internal_leak_kg']>0
    if return_pgns:
        checks['pgns_selected']=not bool(state('LM')['channel30']&0o1000)
        checks['return_disarmed']=bool(state('LM')['channel30']&4)
        checks['no_second_stage_event']=len(final['stage_events'])==int(staged)
        checks['original_clocks_continue']=clock_continuity(start_cycles,{n:state(n)['cycles'] for n in start_cycles},epoch,duration)['passed']
    if staged:
        first_on=next(x['seconds'] for x in trace if not x['ags_ports'][16]&0o2000 and x['ags_ports'][16]&0o1000)
        checks['no_premature_staging']=final['stage_events'][0]['seconds']>=first_on-.2
        checks['ullage_before_ignition']=first_on>=6

    orbit=None
    if orbital:
        from ags_orbit_acceptance import assess
        orbit=assess(trace);checks['independent_orbit_cutoff']=orbit['passed']
        if healthy_return:
            orbit['scope']='Synthetic initialized FP8 orbital abort with healthy PGNS sensors and disarmed handback'
            checks['automatic_then_return']=returned_at is not None and automatic_cutoff is not None and returned_at>=automatic_cutoff+10 and duration-returned_at>=2
            checks['retained_pgns_alignment']=state('LM')['pgns_initialization']['reference_matrix_valid']==1
            checks['post_return_no_restart']=returned_at is not None and all(not row['vehicle']['engine_on'] and not row['vehicle']['ascent_engine']['average_thrust_n'] for row in trace if row['seconds']>returned_at)
        else:checks['failed_pgns_declared']=bool(state('LM')['channel30']&(1<<8)) and not bool(state('LM')['channel30']&((1<<11)|(1<<12)))
        checks['automatic_hold_without_crew_cutoff']=session.memory(0o400)==0
    result=dict(**({'feedback_trace':feedback_trace} if case in FEEDBACK_CASES or combined else {}),**({'rcs_contact_trace':rcs_contact_trace} if case.startswith('rcs-') else {}),passed=all(checks.values()),checks=checks,orbital_acceptance=orbit,pgns_sensor_failure_injected=failed_pgns,clock_evidence=clock_continuity(start_cycles,{n:state(n)['cycles'] for n in start_cycles},epoch,duration),case=case,mode=mode,attachment_epoch=epoch,commands=commands,trace=trace,final=final,
                scope=('Original FP8 automatic cutoff and disarmed handback with live PGNS sensors' if healthy_return else 'Original FP8 orbital abort with initialized navigation and failed PGNS sensors' if orbital else 'Navigation-qualified synthetic abort staging and powered APS response; not orbital-target acquisition'),historical_trajectory_validated=False)

    if combined:
        result.update(case=combined.name,base_case=case,combined_trace=combined.rows)
        if group_recovery:
            from ags_group_evidence import assess
        elif coupled:
            from ags_coupled_evidence import assess
        elif rotation:
            from ags_rotation_evidence import assess
        elif multiaxis:
            from ags_multiaxis_evidence import assess
        elif translation:
            from ags_translation_evidence import assess
        elif operating:
            from ags_operating_evidence import assess
        else:
            from ags_combined_evidence import assess
        result['combined_acceptance']=assess(result)
        result['checks']['combined_recovery']=result['combined_acceptance']['passed']
        result['passed']=all(result['checks'].values())
    return result

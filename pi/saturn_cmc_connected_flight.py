"""Original AS512 staging into original Artemis coast-control takeover.

Synthetic flight fixture and P51/P27 crew initialization. CMC receives no
mission-qualified IMU trajectory; this tests its rate-command interface only.
No staging/enable selector is injected and no vehicle endpoint is replaced.
"""
import copy,json,math,tempfile
from pathlib import Path
from original_runtime import Computer
from saturn_flight import SaturnFlight
from saturn_navigation import IdealSaturnNavigation
from saturn_navigation_acceptance import preflight_roll,check_control_activity,check_releases
from saturn_flight_acceptance import boundary
from saturn_sequence_acceptance import STAGE_MASK
from lvdc_flight_startup import write_flight_profile
from held_input_delivery import HeldInputs
from flight_trace import TraceRecords


def coast(plant):
    p=plant.propulsion
    return not p.stages['SIC']['attached'] and not p.stages['SII']['attached'] and not any(p.stages['SIVB']['commands']) and max(p.stages['SIVB']['fractions'])<1e-6


def run(vehicle_config,navigation_config,bridge=None,progress=None,*,capture=None):
    if capture is not None and (bridge is None or capture.bridge is not bridge or not capture.active):
        raise ValueError('Active recording on the connected bridge required')
    config=copy.deepcopy(vehicle_config)
    if not config.get('cm_control') or config['cm_control']['crew_cmc']:raise ValueError('Initially LVDC-controlled connected vehicle required')
    plant=SaturnFlight(config);nav=IdealSaturnNavigation(**copy.deepcopy(navigation_config))
    if not plant.pad:plant.ground_ignite()
    cm=None;lvdc=None;steps=0;last_control=None;liftoff=False
    feedback=[];events=[];samples=[];frames=TraceRecords();cmframes=TraceRecords();held=HeldInputs(True)
    with tempfile.TemporaryDirectory(prefix='saturn-cmc-flight-') as folder:
        profile=write_flight_profile(Path(folder)/'normal.tsv',20000.,preflight_roll(config,navigation_config))
        if bridge is None:
            lvdc=Computer('AS512');cm=Computer('Artemis072')
            if lvdc.lib.cpu_load(str(Path(folder)/'normal').encode()):raise ValueError('Normal flight load failed')
            for command in (dict(command='selector_enable',powered_stage_mask=STAGE_MASK),dict(command='wire_enable'),dict(command='interrupt_enable')):
                lvdc.command(command)
            if navigation_config and navigation_config.get('request_driven_resolvers'):lvdc.command(dict(command='resolver_enable'))
            state=lambda:json.loads(lvdc.lib.cpu_status())
            def cmd(action,address=0,value=0):
                if action=='input':result=lvdc.lib.cpu_input(address,value)
                elif action=='input_bit':result=lvdc.lib.cpu_input_bit(address&511,address>>9,value)
                elif action=='resolver_sample':result=lvdc.lib.cpu_resolver_sample(address,value)
                elif action=='interrupt_source':return lvdc.command(dict(command=action,bit=address,level=value))
                elif action=='input_read':return lvdc.command(dict(command=action,channel=address))['value']
                else:raise ValueError(action)
                if result:raise ValueError('Original LVDC rejected '+action)
            def drain():return lvdc.command(dict(command='wire_drain'))['frames'],lvdc.command(dict(command='selector_drain'))['events']
        else:
            from run_cm_saturn_receiver_cfs_acceptance import ReceiverComputer
            cm=ReceiverComputer(bridge,'CM');cm.bulk_wire_capture=True;cm.parallel_barriers=True
            for action,value in (('selector_enable',STAGE_MASK),('wire_enable',0),('interrupt_enable',1)):
                if action != 'wire_enable' or capture is None:bridge.command('LVDC',action,0,value)
            if navigation_config and navigation_config.get('request_driven_resolvers'):bridge.command('LVDC','resolver_enable',0,2)
            state=lambda:bridge.states['LVDC']['state']
            def cmd(action,address=0,value=0):
                p=bridge.command('LVDC',action,address,value)
                return p['input_read'] if action=='input_read' else p
            def drain(recorded=None):
                rows=[];wire=[]
                for _ in range(state()['selector']['pending_events']):
                    p=bridge.command('LVDC','selector_pop')
                    if not p['wire_available']:raise ValueError('Missing original selector')
                    rows.append(dict(stage_mask=p['wire_address'],address=p['wire_value']&127,complemented=bool(p['wire_value']&128),cycle=p['wire_cycle'],sequence=p['wire_sequence']))
                if recorded is not None:return recorded['LVDC'],rows
                for _ in range(8192):
                    p=bridge.command('LVDC','wire_pop')
                    if not p['wire_available']:return wire,rows
                    wire.append(dict(address=p['wire_address'],value=p['wire_value'],cycle=p['wire_cycle'],sequence=p['wire_sequence']))
                raise ValueError('Unbounded LVDC outputs')
        if capture is None:cm.command(dict(command='wire_enable'))
        raw=cm.advance
        def advance(seconds,ceil_boundary=False):
            nonlocal steps,last_control,liftoff
            n=round(seconds/.02)
            if n<0 or abs(n*.02-seconds)>1e-8:raise ValueError('Shared 20 ms boundary required')
            for _ in range(n):
                s=state();cycle=s['cycles'];values=nav.sample(plant,cycle,s['as512_navigation']['resolver_operands'])
                held.deliver(values,lambda a,v:cmd('input',a,v),lambda a,v:cmd('resolver_sample',a,v))
                if not liftoff and (plant.pad.liftoff if plant.pad else steps==900):cmd('input_bit',0o57|(25<<9),1);liftoff=True
                if capture is not None:bridge.command('AGS','input_bit',4|(15<<9),0)
                raw(.02,ceil_boundary=True)
                recorded=capture.barrier(steps+1) if capture is not None else None
                if lvdc is not None:lvdc.advance(.02,ceil_boundary=True)
                rows=recorded['CM'] if recorded is not None else cm.command(dict(command='wire_drain'))['frames'];cmframes.extend(rows)
                for row in rows:plant.cm_control.receiver.consume(row)
                wire,selectors=drain(recorded) if recorded is not None else drain();frames.extend(wire);events.extend(selectors)
                for item in boundary(plant,wire,selectors,state()['cycles']):
                    if item.get('command')=='input_bit':
                        cmd('input_bit',item['port']|(item['bit']<<9),item['level'])
                        if item.get('source')=='CMC control DIN9':
                            word=cmd('input_read',item['port'])
                            if (word>>item['bit'])&1!=item['level']:raise ValueError('Original LVDC control contact readback failed')
                    else:cmd('interrupt_source',item['bit'],item['level'])
                    feedback.append(item)
                last_control=check_control_activity(state(),wire,last_control);steps+=1
                if steps%2500==0:
                    row=dict(seconds=plant.seconds,source=plant.cm_control.source,coast=coast(plant),iu_enabled=plant.cm_control.iu_enabled)
                    samples.append(row)
                    if progress:progress(row)
        cm.advance=advance
        def keys(text):
            for k in text:cm.command(dict(command='key',key={'V':'VERB','N':'NOUN','E':'ENTER','R':'RSET','P':'PRO'}.get(k,k)))
            advance(2.)
        try:
            from cm_star_alignment import procedure
            schedule=procedure();now=0.
            for event in schedule['events']:
                advance(event['at']-now);now=event['at']
                if event['action']=='input':cm.lib.cpu_input(event['address'],event['value'])
                elif event['action']=='optics_batch':cm.command(dict(command='optics',axis='shaft' if event['address']==0o36 else 'trunnion',counts=event['value']))
                else:raise ValueError(event['action'])
            advance(schedule['duration']-now)
            if cm.status()['pgns_initialization']['reference_matrix_valid']!=1:raise ValueError('Original P51 initialization failed')
            keys('RV37E00E');cm.lib.cpu_input(0o30,0o37777&~0o20400)
            from agc_p27 import apply_block
            apply_block(cm,6*0o400+(0o1710-0o1400),[0,256,0o77777^256,0])
            for text in ('V48E','V21E30000E','V34E','V46E'):keys(text)
            while not (coast(plant) and plant.cm_control.iu_enabled):
                if plant.seconds>=1200:raise ValueError('Original staging/coast/IU-enable handoff absent')
                advance(.02)
            check_releases(plant);before=plant.snapshot();plant.cm_control.config['crew_cmc']=True
            cm.lib.cpu_input(0o31,0o37777&~1);advance(2.);controlled=plant.snapshot()
            cm.lib.cpu_input(0o31,0o37777);advance(2.);neutral=plant.snapshot()
            plant.cm_control.config['crew_cmc']=False;advance(2.);after=plant.snapshot()
            contacts=[row['level'] for row in feedback if row.get('source')=='CMC control DIN9']
            checks=dict(original_staging=True,original_enable=any(e['address']==0o31 for e in before['cm_control']['events']),
                original_cmc_output=any(controlled['cm_control']['receiver']['counts']),cmc_selected=controlled['cm_control']['source']=='CMC',
                actual_aps_impulse=plant.propulsion.ullage.burned>before['propulsion']['ullage']['consumed_mass_kg'],
                neutral_counts=neutral['cm_control']['receiver']['counts']==[0,0,0],lvdc_return=after['cm_control']['source']=='LVDC',
                lvdc_contact_readback=contacts==[0,1,0],continuous_clock=before['seconds']<controlled['seconds']<after['seconds'],
                healthy=plant.fault is None and not state()['failure'] and not cm.status().get('failure'))
            from connected_event_clock import delivery_report
            routing=delivery_report(events,plant.selector_delivery)
            return dict(passed=all(checks.values()),checks=checks,selector_routing=routing,
                control_and_routing_passed=all(checks.values()) and routing['complete'],before=before,controlled=controlled,neutral=neutral,after=after,
                feedback=feedback,events=events,wire=frames.snapshot(),cm_wire=cmframes.snapshot(),samples=samples,profile=profile,
                historical_trajectory_validated=False,cmc_navigation_qualified=False,
                scope='Original AS512 staged flight into Artemis rate-command takeover and LVDC return; synthetic initialization and estimated analog gains')
        finally:cm.advance=raw

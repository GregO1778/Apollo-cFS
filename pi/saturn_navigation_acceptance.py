"""Normal original AS-512 connected to staged mechanics and ideal IU sensors.

The default fixture is synthetic free flight. Optional pad and atmosphere
configurations do not establish a calibrated historical launch. Original flight words are preserved.
"""
import argparse,copy,hashlib,json,math,sys,tempfile
from pathlib import Path
from flight_trace import TraceRecords
from held_input_delivery import HeldInputs
from original_runtime import Computer
from lvdc_flight_startup import write_flight_profile
from saturn_sequence_acceptance import STAGE_MASK
from saturn_flight import SaturnFlight
from saturn_flight_fixture import configuration
from saturn_flight_acceptance import boundary
from saturn_navigation import IdealSaturnNavigation


def model_source_identity():
    """Freeze every top-level model, including optional modules not imported yet.

    Loaded local package modules are included too. This is deliberately broader
    than the current import set: configured models may first load during flight.
    """
    root=Path(__file__).resolve().parent;paths=set(root.glob('*.py'))
    for module in tuple(sys.modules.values()):
        name=getattr(module,'__file__',None)
        if name:
            path=Path(name).resolve()
            if path.suffix=='.py' and path.is_relative_to(root):paths.add(path)
    return {p.relative_to(root).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(paths)}


def navigation_configuration():
    return dict(component='payload',offset_m=[0.,0.,0.],base_to_body=[.5,-.5,-.5,-.5],
                platform_to_inertial=[.5,-.5,-.5,-.5],encoder_signs=[-1,-1,-1],encoder_zero_rad=[0.,0.,0.],
                platform_to_counter=[[0,1,0],[0,0,1],[1,0,0]],initial_words=[0,0,0],phase_m_s=[[0,0],[0,0],[0,0]],
                provenance='Explicit synthetic cyclic platform mounting and counter assignment, ideal negative shaft encoder signs; not AS-512 calibrated installation')


def plant_configuration():
    c=configuration();c['body_rate_rad_s']=[.003,.003,.003]
    c['provenance']+='; three-axis .003 rad/s initial bench excitation'
    return c


def preflight_roll(vehicle_config=None,navigation_config=None):
    """Saved preflight reading from the same rigid mount used by live sensors."""
    plant=SaturnFlight(copy.deepcopy(plant_configuration() if vehicle_config is None else vehicle_config))
    nav=IdealSaturnNavigation(**copy.deepcopy(navigation_configuration() if navigation_config is None else navigation_config))
    point=plant.point_state(nav.component,nav.offset)
    angle=math.degrees(nav.geometry.angles(point['body_to_inertial'])[0])
    # Keep the established zero-roll startup image and instruction timing.
    return angle if angle != 0. else None


def check_control_activity(state,frames,last_control_cycle):
    """Fail closed when flight software halts or the bench loses control output.

    LE50 is the AS-512 EVENTS_PROCESSOR insufficient-downrange-velocity halt
    at instruction address 4/16/0/053 (octal). PIO172 clamps ladder outputs;
    the model applies that zero-command effect, but the run still fails.
    The one-second freshness bound is an acceptance contract, not calibration.
    """
    hop=state['pc']
    address=(((hop>>25)&1)|((hop<<1)&6),(hop>>2)&15,(hop>>6)&1,(hop>>7)&255)
    if address==(4,0o16,0,0o53):
        raise ValueError('AS-512 LE50 insufficient-downrange-velocity flight halt')
    for frame in frames:
        # MINOR_LOOP calls U.DO00 with =O0024 (four octal digits,
        # left-justified in the 27-bit listing; runtime drops its parity bit).
        # U.DO00 sets DO4/DO6, freezes ladder rates and inhibits guidance.
        if frame['address']==0o16 and frame['value'] & 0o1200000 == 0o1200000:
            raise ValueError('Original DO4/DO6 guidance-failure output asserted: flight execution failed')
        if frame['address']==0o172:
            raise ValueError('Original PIO172 ladder clamp asserted: flight execution failed')
        if frame['address'] in (0o152,0o146,0o156):last_control_cycle=frame['cycle']
    if state['cycles']*168/2048000>2 and (last_control_cycle is None or (state['cycles']-last_control_cycle)*168/2048000>1):
        raise ValueError('Original attitude-control output is stale by more than one second')
    mode_code=state.get('as512_navigation',{}).get('mode_code24')
    if type(mode_code) is not int or not 0<=mode_code<(1<<26):
        raise ValueError('Original mode-code 24 observation is missing; rebuild the LVDC adapter')
    # GFP P.ACTF=12, U.BITO P.SET,P.ACTF,D.VMC4 in AC50. B12
    # occupies runtime bit 25-12 (the archive's parity bit is omitted).
    if mode_code & (1<<(25-12)):
        raise ValueError('Original APS attitude-control test failure (mode code 24 ACTF)')
    return last_control_cycle


def exercise(*args,expected_halt=False,expected_resolver_rejection=False,**kwargs):
    """Explicit negative diagnostics require the named failure, never successful flight."""
    if expected_halt and expected_resolver_rejection:raise ValueError('Choose only one negative diagnostic')
    try:
        result=_exercise(*args,**kwargs)
    except ValueError as error:
        context=getattr(error,'validation_context',None)
        if expected_resolver_rejection:
            if not context or not str(error).startswith('Original program left normal fine resolver mode at '):raise
            if context['state']['as512_navigation']['resolver_operands']!=[0o203250152,0o353257152]:raise
            if not context['plant']['pad'] or not context['plant']['pad']['liftoff']:raise
            return dict(context,passed=False,negative_test_passed=True,flight_execution_passed=False,error=str(error),full_saturn_flight_validated=False,scope='Unsupported yaw-backup resolver transition rejected; not successful flight')
        if not expected_halt:raise
        if str(error)!='AS-512 LE50 insufficient-downrange-velocity flight halt' or not context:raise
        ladder=context['plant']['ladder']
        if not ladder['clamped'] or not all(c['received'] and c['radians']==0. for c in ladder['channels'].values()):
            raise ValueError('LE50 occurred without verified zero-command clamp') from error
        return dict(context,passed=False,negative_test_passed=True,error=str(error),full_saturn_flight_validated=False,
                    scope='Expected failure diagnostic only; original flight remains halted')
    if expected_halt:raise ValueError('Expected LE50 halt did not occur')
    if expected_resolver_rejection:raise ValueError('Expected resolver-mode rejection did not occur')
    return result


def check_releases(plant):
    """Require ordered main releases and account for configured optional bodies."""
    from saturn_jettison import NAME
    names=[body.name for body in plant.bodies];main=['SIC','SII_AFT','SII']
    allowed=set(main)|({'TOWER'} if plant.tower else set())|({NAME} if plant.propulsion.jettison else set())
    if any(n not in allowed for n in names) or len(names)!=len(set(names)) or [n for n in names if n in main]!=main:
        raise ValueError('Normal-flight original program did not complete ordered modeled releases')
    if plant.propulsion.jettison and (NAME in names)!=plant.propulsion.jettison.released:
        raise ValueError('Ullage-pack body and physical release disagree')
    if plant.tower and plant.tower['configuration']['automatic_crew_after_aft_release_s'] is not None and names.count('TOWER')!=1:
        raise ValueError('Configured nominal crew tower jettison did not complete')


def _exercise(input_word,input_bit,interrupt,advance,drain,state,read,steps=1500,vehicle_config=None,navigation_config=None,*,compact_records=False,progress=None,resolver_sample=None,suppress_unchanged_inputs=False):
    if type(steps) is not int or steps<1500:raise ValueError("At least 1500 integer navigation boundaries are required")
    vehicle_config=copy.deepcopy(plant_configuration() if vehicle_config is None else vehicle_config)
    navigation_config=copy.deepcopy(navigation_configuration() if navigation_config is None else navigation_config)
    plant=SaturnFlight(vehicle_config)
    if not plant.pad:plant.ground_ignite()
    nav=IdealSaturnNavigation(**navigation_config)
    delivery=HeldInputs(suppress_unchanged_inputs)
    liftoff_sent=False;liftoff_input=None
    if type(compact_records) is not bool:raise ValueError('Explicit record retention mode required')
    frames=TraceRecords() if compact_records else [];inputs=TraceRecords() if compact_records else []
    events=[];feedback=[];samples=[];last_control_cycle=None
    # Record the actual rigid instrument point, including its rotational
    # velocity. COM samples cannot be substituted across propellant depletion
    # and staging when comparing against an IU-referenced flight report.
    trajectory_samples=[plant.point_state(nav.component,nav.offset)]
    for step in range(steps):
        cycle=state()['cycles'];words=[read(a) for a in (0o300,0o340)]
        try:values=nav.sample(plant,cycle,words)
        except ValueError as error:
            error.validation_context=dict(step=step,cycles=cycle,liftoff_input=liftoff_input,plant=plant.snapshot(),navigation=nav.snapshot(),state=state(),last_frames=frames[-12:],last_samples=samples[-5:],trajectory_samples=trajectory_samples)
            raise
        delivery.deliver(values,input_word,resolver_sample)
        inputs.append(dict(cycle=cycle,values=values))
        if not liftoff_sent and (plant.pad.liftoff if plant.pad else step==900):
            input_bit(0o57,25,1);liftoff_sent=True
            liftoff_input=dict(port=0o57,bit=25,level=1,cycle=cycle,source='pad displacement' if plant.pad else 'synthetic fixed step')
        advance(step+1);wire,selectors=drain();frames.extend(wire);events.extend(selectors)
        try:
            for item in boundary(plant,wire,selectors,state()['cycles']):
                if item.get('command')=='input_bit':input_bit(item['port'],item['bit'],item['level'])
                else:interrupt(item['bit'],item['level'])
                feedback.append(item)
            last_control_cycle=check_control_activity(state(),wire,last_control_cycle)
        except ValueError as error:
            error.validation_context=dict(step=step,cycles=state()['cycles'],liftoff_input=liftoff_input,plant=plant.snapshot(),navigation=nav.snapshot(),state=state(),last_frames=wire,last_samples=samples[-5:],trajectory_samples=trajectory_samples)
            raise
        if step%50==49:
            samples.append(dict(seconds=plant.seconds,position_m=plant.position[:],body=plant.body.snapshot(),navigation=nav.snapshot()))
            trajectory_samples.append(plant.point_state(nav.component,nav.offset))
        if progress is not None and (step+1)%2500==0:
            progress(dict(boundaries=step+1,seconds=plant.seconds,cycles=state()['cycles'],mode_code24=state()['as512_navigation']['mode_code24'],plant=plant.snapshot()))
    if trajectory_samples[-1]['seconds']!=plant.seconds:
        trajectory_samples.append(plant.point_state(nav.component,nav.offset))
    s=state()
    if steps>=40000:check_releases(plant)
    if s['failure'] or s['selector']['fault']:raise ValueError('Original engine or selector fault')
    original=s['as512_navigation']
    if not original['flight_mode_indicator']&(1<<25) or not original['flight_flag'] or original['status_word']==(0o330000000>>1):
        raise ValueError('Original normal-flight initialization did not complete')
    if not any(original['raw_accelerometers']):raise ValueError('Original navigation did not read the vehicle counters')
    if not any(any(x for x in pair) for pair in nav.counters.totals):raise ValueError('No vehicle-derived accelerometer counts')
    if not all(x['received'] for x in plant.ladder.channels.values()):raise ValueError('Missing original control outputs')
    if not any(abs(x)>1e-6 for x in nav.angles):raise ValueError('No rotating vehicle feedback')
    return dict(passed=True,input_delivery=dict(suppressed=suppress_unchanged_inputs,writes=delivery.writes,skipped=delivery.skipped),liftoff_input=liftoff_input,frames=frames.snapshot() if compact_records else frames,events=events,feedback=feedback,inputs=inputs.snapshot() if compact_records else inputs,samples=samples,trajectory_samples=trajectory_samples,
                plant=plant.snapshot(),navigation=nav.snapshot(),state=s,configuration=vehicle_config,
                navigation_configuration=navigation_config,full_saturn_flight_validated=False,
                scope='Normal original program with ideal sampled vehicle sensors and synthetic mechanics; no historical launch or sensor calibration')


def native(steps=1500,vehicle_config=None,navigation_config=None,preflight_gmt_seconds=20000.,expected_halt=False,expected_resolver_rejection=False,*,detailed_sampling=False,compact_records=False,progress=None,suppress_unchanged_inputs=False):
    source_identity=model_source_identity()
    c=Computer('AS512')
    with tempfile.TemporaryDirectory(prefix='saturn-navigation-') as folder:
        path=Path(folder)/'normal.tsv';profile=write_flight_profile(path,preflight_gmt_seconds,preflight_roll(vehicle_config,navigation_config))
        if c.lib.cpu_load(str(path.with_suffix('')).encode()):raise ValueError('Normal flight load failed')
        for command in (dict(command='selector_enable',powered_stage_mask=STAGE_MASK),dict(command='wire_enable'),dict(command='interrupt_enable')):c.command(command)
        if navigation_config and navigation_config.get('request_driven_resolvers'):c.command(dict(command='resolver_enable'))
        def resolver_sample(bank,value):
            if c.lib.cpu_resolver_sample(bank,value):raise ValueError('Original resolver sample rejected')
        def input_word(port,value):
            if c.lib.cpu_input(port,value):raise ValueError('Original input rejected')
        def input_bit(port,bit,value):
            if c.lib.cpu_input_bit(port,bit,value):raise ValueError('Original bit input rejected')
        def drain():return c.command(dict(command='wire_drain'))['frames'],c.command(dict(command='selector_drain'))['events']
        # Flight guards require current raw CPU/navigation status, not repeated
        # decoding of the entire historical telemetry dictionary at each 20 ms
        # boundary. Keep full decoded evidence at completion/failure. Read-only
        # operand diagnostics can explicitly retain per-boundary status hooks.
        state=c.status if detailed_sampling else lambda:json.loads(c.lib.cpu_status())
        try:
            r=exercise(input_word,input_bit,lambda b,v:c.command(dict(command='interrupt_source',bit=b,level=v)),
                       lambda n:c.advance(.02,ceil_boundary=True),drain,state,
                       lambda address:c.lib.cpu_memory(2*48+0o17*3+2,address),steps,vehicle_config,navigation_config,expected_halt=expected_halt,expected_resolver_rejection=expected_resolver_rejection,compact_records=compact_records,progress=progress,suppress_unchanged_inputs=suppress_unchanged_inputs,resolver_sample=resolver_sample)
        except (ValueError,RuntimeError) as error:
            if getattr(error,'validation_context',None) is not None:
                error.validation_context.update(state=c.status(),model_source_sha256=source_identity,
                    profile=profile,configuration=vehicle_config,navigation_configuration=navigation_config,
                    model_sources_unchanged=all(model_source_identity().get(k)==v for k,v in source_identity.items()))
            raise
        r['state']=c.status()
        after=model_source_identity()
        if any(after.get(k)!=v for k,v in source_identity.items()):raise RuntimeError('Flight model sources changed during execution')
        r['model_source_sha256']=source_identity
        r['profile']=profile;return r


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--steps',type=int,default=1500);p.add_argument('--vehicle-config',type=Path);p.add_argument('--navigation-config',type=Path);p.add_argument('--preflight-gmt',type=float,default=20000.);p.add_argument('--compact-records',action='store_true');p.add_argument('--progress',type=Path);a=p.parse_args()
    try:result=native(a.steps,json.loads(a.vehicle_config.read_text()) if a.vehicle_config else None,json.loads(a.navigation_config.read_text()) if a.navigation_config else None,a.preflight_gmt,compact_records=a.compact_records,progress=(lambda r:a.progress.write_text(json.dumps(r)+'\n')) if a.progress else None)
    except (ValueError,RuntimeError) as error:
        result=dict(passed=False,error=str(error),validation_context=getattr(error,'validation_context',None),full_saturn_flight_validated=False)
    a.output.write_text(json.dumps(result,indent=2)+'\n')
    print('PASS: '+str(result['frames']['record_count'] if isinstance(result['frames'],dict) else len(result['frames']))+' frames' if result['passed'] else 'FAIL: '+result['error'])
    raise SystemExit(not result['passed'])

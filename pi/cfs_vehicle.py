"""20 ms vehicle coupling to freshly started, paused original-engine cFS apps.

Exclusive loopback bridge access is required. Simulation time is independent
of wall time. A failed input or barrier stops the run without rollback.
"""
import argparse
import copy
from fractions import Fraction
import json
from pathlib import Path
import socket
import time
from collections import deque
from lunar_environment import LunarEnvironment
from navigation_link import NavigationLink
from cdu_zero_link import CduZeroLink
from procedure_schedule import VehicleProcedure, apply_event
from reference_frames import AttitudeCduLink
from original_cfs_client import ACTIONS, TARGETS, encode
from validate_original_cfs import RATES, validate_sample

def confirm_command(before,after,action,address,value):
    if after['command_count']!=before['command_count']+1:
        raise ValueError('Unexpected command count; exclusive bridge access required')
    if (after['last_operation'],after['last_address'],after['last_value'])!=(ACTIONS[action],address,value):
        raise ValueError('Applied command differs from request')
    if after['rejected_commands']!=before['rejected_commands']:
        raise ValueError('cFS rejected the input')

def check_barrier(states,sequence):
    for name in TARGETS:
        s=validate_sample(states[name])
        if not s['paused'] or s['step_sequence']!=sequence:
            raise ValueError(name+': lost paused step barrier')
        error=Fraction(s['cycles'],1)/RATES[name]-Fraction(sequence,50)
        if not 0<=error<=Fraction(1,1000):raise ValueError(name+': clock outside barrier')

class Bridge:
    def __init__(self):
        self.states={}
        self.sent=0;self.confirmed=0;self.received=0;self.failures=deque(maxlen=8)
        self.request=None;self.phase='idle';self.started=time.monotonic()
        self.telemetry=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        self.commands=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        try:
            self.telemetry.bind(('127.0.0.1',5013));self.telemetry.settimeout(.25)
            self.commands.connect(('127.0.0.1',8052));self.commands.settimeout(3)
        except Exception:self.close();raise
    def close(self):
        self.telemetry.close();self.commands.close()
    def diagnostics(self):
        return dict(commands_sent=self.sent,commands_confirmed=self.confirmed,telemetry_received=self.received,
                    recent_failures=copy.deepcopy(list(self.failures)),automatic_retries=False)
    def _failure(self,error):
        states={n:{k:s.get(k) for k in ('cycles','scheduler_ticks','paused','fault','command_count','rejected_commands','step_sequence','last_operation','last_address','last_value')} for n,s in self.states.items()}
        self.failures.append(dict(seconds_since_connect=time.monotonic()-self.started,phase=self.phase,
                                  request=copy.deepcopy(self.request),error_type=type(error).__name__,error=str(error),observed=states))
    def wait(self,predicate,timeout=5):
        self.phase='telemetry';deadline=time.monotonic()+timeout
        try:
            while time.monotonic()<deadline:
                try:raw=self.telemetry.recv(8192)
                except socket.timeout:continue
                self.received+=1
                s=json.loads(raw);validate_sample(s)
                for field in ('command_count','rejected_commands','step_sequence','last_operation','last_address','last_value'):
                    if type(s.get(field))!=int:raise ValueError('Updated cFS step telemetry required')
                self.states[s['computer']]=s
                if predicate():return
            raise TimeoutError('Applied-command telemetry missing')
        except Exception as error:
            if self.request is None:self._failure(error)
            raise
    def observe_for_recovery(self):
        # Read current telemetry after uncertain acknowledgements. Do not retry
        # the failed mutation or authorize flight continuation from these samples.
        until=time.monotonic()+.2
        seen={}
        initial={n:s['scheduler_ticks'] for n,s in self.states.items()}
        def current():
            for name,state in self.states.items():
                if state['scheduler_ticks']>initial.get(name,-1):seen[name]=True
            return len(seen)==4 and time.monotonic()>=until
        self.wait(current,timeout=5)
    def restart_computers(self):
        import struct
        # The caller first confirms pause, so each old command count is nonzero.
        for index,name in enumerate(TARGETS):
            if self.states[name]['paused']!=1 or self.states[name]['command_count']<1:
                raise ValueError('Confirmed pause required before executive restart')
            self.request=dict(computer=name,action='executive_restart');self.phase='restart request'
            try:
                self.commands.send(struct.pack('>4sBBBBii',b'APO2',index,18,0,0,0,0));self.sent+=1
                if json.loads(self.commands.recv(1024)).get('restart_requested') is not True:
                    raise ValueError('Executive restart rejected')
                self.wait(lambda:self.states[name]['command_count']==0 and self.states[name]['cycles']==0
                          and self.states[name]['step_sequence']==0 and self.states[name]['paused']==1
                          and self.states[name]['fault']==0,timeout=30)
                self.confirmed+=1
            except Exception as error:
                self._failure(error);raise
            finally:self.request=None;self.phase='idle'
        check_barrier(self.states,0)
    def command(self,name,action,address=0,value=0):
        self.request=dict(computer=name,action=action,address=address,value=value);self.phase='send'
        try:
            before=self.states[name]
            self.request['prior_command_count']=before['command_count']
            self.commands.send(encode(name,action,address,value));self.sent+=1
            self.phase='acknowledgement'
            if json.loads(self.commands.recv(1024)).get('queued_on_bus') is not True:raise ValueError('Command not queued')
            self.wait(lambda:self.states[name]['command_count']>=before['command_count']+1)
            self.phase='confirmation'
            confirm_command(before,self.states[name],action,address,value)
            self.confirmed+=1
            return self.states[name]
        except Exception as error:
            self._failure(error)
            kind=TimeoutError if isinstance(error,TimeoutError) else ValueError
            raise kind(f'{name} {action} ({address}, {value}), {self.phase}: {error}') from error
        finally:self.request=None;self.phase='idle'

def deliver_navigation(bridge,sequence,link,zero_link,attitude_link=None):
    if link:
        prior_assertions=zero_link.assertions
        zero_link.deliver(bridge.states['LM']['state'],Fraction(sequence,50),lambda axis:bridge.command('AGS','ags_packet',axis,0))
        if attitude_link:
            for _ in range(zero_link.assertions-prior_assertions):attitude_link.reset()
        while True:
            state=bridge.command('LM','navigation_pop')
            if not state['navigation_available']:break
            link.transmit(state['navigation_word'],state['navigation_cycle'])
        def receive(word):
            if not bridge.states['AGS']['state']['discrete_inputs']&0o200000:return -2
            bridge.command('AGS','ags_packet',0o17,word)
            return 0
        link.deliver(Fraction(sequence,50),receive)

def vehicle_slice(bridge,candidate,sequence,link=None,zero_link=None,attitude_link=None):
    """Apply one 20 ms coupled interval; caller commits only after confirmation."""
    if getattr(candidate,'imu_fine_torquer',None) is not None:
        raise ValueError('Fine torquer requires PhysicalLmCoupling with cycle-timed output ownership')
    lm=bridge.states['LM']['state'];ags=bridge.states['AGS']['state']
    candidate.radar.bind_lgc(lm)
    channel=(lm['channel33']|0o140)&~(0o40 if candidate.radar.position==1 else 0o100)
    if candidate.radar.lgc_controlled:channel &= ~2
    bridge.command('LM','input',0o33,channel)
    for r in candidate.radar_samples():
        bridge.command('LM','radar',r['selection']|(int(r['good'])<<3)|(int(r['high_scale'])<<4),r['word'])
    for address,count in zip((0o36,0o35),candidate.radar.resolver_feedback(candidate.elapsed)):
        if count:bridge.command('LM','radar_resolver',address,count)
    if getattr(candidate,'ags_atca',None) is not None:lm=dict(lm,ags_ports=ags['ports'][:])
    signals=candidate.step(.02,ags['ports'][16],lm)
    if attitude_link:
        changes=attitude_link.plan(candidate.attitude,candidate.stable,lm,ags,candidate.elapsed)
        for axis,count in enumerate(changes):
            if count:apply_event(bridge,dict(computer='LM',action='shared_cdu',address=0o32+axis,value=count))
        attitude_link.commit(changes)
    if any(not -131072<=v<=131071 for v in signals['asa']):raise ValueError('Acceleration pulse count exceeds AGS input range')
    for axis in range(3):
        remaining=signals['pipa'][axis]
        while remaining:
            batch=max(-1000,min(1000,remaining))
            bridge.command('LM','pipa_batch',0o37+axis,batch)
            remaining-=batch
        bridge.command('AGS','ags_packet',0o14+axis,signals['asa'][axis]&0o777777)
    if 'asa_gyro' in signals:
        # FP8 DAX <- 6010 (p), DAY <- 6002 (q), DAZ <- 6004 (r).
        for channel,count in zip((0o13,0o11,0o12),signals['asa_gyro']):
            if not 0<=count<4096:raise ValueError('ASA gyro counter overflow')
            bridge.command('AGS','ags_packet',channel,count)
    port=ags['discrete_inputs']
    feedback=port&~0o4000 if signals['engine_on'] else port|0o4000
    if candidate.ags_atca:
        from ags_ces_contacts import feedback as ces_feedback
        feedback=ces_feedback(port,lm,signals['engine_on'],candidate.propulsion_detached,candidate.ags_atca.mode)
    if feedback!=port:bridge.command('AGS','input',4,feedback)
    for name in TARGETS:bridge.command(name,'step',sequence,2)
    check_barrier(bridge.states,sequence)
    deliver_navigation(bridge,sequence,link,zero_link,attitude_link)
    return candidate

def run(duration,configuration=None,navigation=False,enable_receiver=False,separate_at=None,procedure=None,attitude_cdu=False,staging_contacts=None,staging_power_events=None):
    if isinstance(configuration,dict) and 'imu_fine_torquer' in configuration:
        raise ValueError('Fine torquer requires PhysicalLmCoupling with cycle-timed output ownership')
    if type(duration) not in (int,float) or not 0<duration<=60 or (Fraction(str(duration))*50).denominator!=1:
        raise ValueError('Duration must be a multiple of 0.02 seconds, at most 60 seconds')
    from lm_staging import power_schedule
    power_events=power_schedule(staging_power_events,duration)
    if power_events and (not isinstance(configuration,dict) or 'power_response' not in configuration.get('staging_sequence',{})):raise ValueError('Supply events require estimated RC staging')
    if enable_receiver and (not navigation or duration<6):raise ValueError('Receiver procedure needs navigation and at least six seconds')
    schedule=VehicleProcedure(procedure,duration,navigation,enable_receiver,asa_gyro=isinstance(configuration,dict) and "asa_gyro_calibration" in configuration, radar_resolver=bool(isinstance(configuration,dict) and configuration.get("radar",{}).get("rendezvous_acquisition",{}).get("lgc_control"))) if procedure is not None else None
    if attitude_cdu and not navigation:raise ValueError('Attitude CDU requires the navigation common-zero connection')
    if attitude_cdu and schedule:
        for e in schedule.procedure['events']:
            if (e['computer']=='LM' and (e['action']=='shared_cdu' or e['action']=='pulse' and 0o32<=e['address']<=0o34) or
                e['computer']=='AGS' and e['action'] in ('input','input_bit','ags_packet') and (e['address']&511)<=2):
                raise ValueError('Procedure conflicts with automatic attitude CDU inputs')
    attitude_link=AttitudeCduLink() if attitude_cdu else None
    model=LunarEnvironment({} if configuration is None else configuration)
    if staging_contacts is not None:
        keys=('master_arm','stage_fire','ces_fire','abort_stage')
        if not isinstance(staging_contacts,dict) or set(staging_contacts)!=set(keys):raise ValueError('Complete crew/CES staging contacts required')
        model.staging_command(*(staging_contacts[k] for k in keys))
    if separate_at is not None:
        if model.staging_sequence is not None:raise ValueError('Use EDS contacts instead of a scheduled direct release')
        if type(separate_at) not in (int,float) or not 0<=separate_at<duration or (Fraction(str(separate_at))*50).denominator!=1 or not model.attached:
            raise ValueError('Separation requires an attached stage and a 20 ms boundary within the run')
    link=NavigationLink() if navigation else None
    zero_link=CduZeroLink() if navigation else None
    report={'completed':False,'full_mission_validated':False,'mode':'externally stepped cFS vehicle',
            'quantum_seconds':.02,'trace':[]}
    if schedule:report['procedure']=schedule.report
    bridge=Bridge()
    try:
        bridge.wait(lambda:len(bridge.states)==4)
        check_barrier(bridge.states,0)
        if any(s['cycles'] for s in bridge.states.values()):raise ValueError('Restart cFS before connecting a vehicle')
        if zero_link:zero_link.deliver(bridge.states['LM']['state'],0,lambda axis:bridge.command('AGS','ags_packet',axis,0))
        report['initial_computers']=copy.deepcopy(bridge.states)
        if schedule:schedule.check(0,bridge.states)
        if link:bridge.command('LM','navigation_enable')
        for sequence in range(1,int(Fraction(str(duration))*50)+1):
            if schedule:schedule.apply(sequence-1,bridge)
            if enable_receiver:
                if sequence==101:bridge.command('AGS','input',5,0o757777)
                if sequence==156:bridge.command('AGS','input',5,0o777777)
                if sequence==211:bridge.command('AGS','deda_buffer',0o414,10000)
            candidate=copy.deepcopy(model)
            for event in power_events.get(sequence-1,[]):candidate.staging_power(event['channel'],event['powered'])
            if separate_at is not None and Fraction(sequence-1,50)==Fraction(str(separate_at)):
                candidate.separate();candidate.stage_events[-1]['command_source']='scenario schedule'
            candidate=vehicle_slice(bridge,candidate,sequence,link,zero_link,attitude_link)
            model=candidate
            report['trace'].append({'sequence':sequence,'vehicle':model.snapshot(),
                                    'cycles':{n:s['cycles'] for n,s in bridge.states.items()}})
            if attitude_link:report['trace'][-1]['attitude_cdu']=attitude_link.snapshot()
            if schedule:schedule.check(sequence,bridge.states)
        if attitude_link:
            attitude_link.plan(model.attitude,model.stable,bridge.states['LM']['state'],bridge.states['AGS']['state'],model.elapsed)
            if attitude_link.reacquiring:raise ValueError('Run ended before CDU reacquisition completed')
        report.update(completed=True,vehicle=model.snapshot(),computers=copy.deepcopy(bridge.states))
        if schedule:schedule.report['passed']=True
        if link:report.update(navigation=link.snapshot(),navigation_delivery_quantum_seconds=.02,cdu_zero=zero_link.snapshot())
    except Exception as exc:
        report.update(error=str(exc),last_confirmed_vehicle=model.snapshot(),computers=copy.deepcopy(bridge.states))
    finally:
        if attitude_link:report['attitude_cdu']=attitude_link.snapshot()
        failures=[]
        for name in TARGETS:
            try:bridge.command(name,'pause')
            except Exception as exc:failures.append(name+': '+str(exc))
        report['all_computers_paused']=not failures and len(bridge.states)==4 and all(s['paused']==1 for s in bridge.states.values())
        if failures:report['cleanup_error']='; '.join(failures)
        if schedule:schedule.report['passed']=schedule.report['passed'] and report['all_computers_paused']
        bridge.close()
    return report

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--seconds',type=float,default=1)
    p.add_argument('--configuration',type=Path)
    p.add_argument('--navigation',action='store_true',help='Connect PGNS downlink; delivery occurs at paused 20 ms barriers')
    p.add_argument('--enable-receiver',action='store_true',help='Schedule original DEDA 414 +10000 receive request')
    p.add_argument('--separate-at',type=float,help='Scenario-commanded release at the specified simulation second')
    p.add_argument('--procedure',type=Path,help='Timed hardware inputs and telemetry checks during vehicle coupling')
    p.add_argument('--attitude-cdu',action='store_true',help='Drive shared angle pulses from model orientation; conservative 50 Hz bench envelope')
    p.add_argument('--output',type=Path,default=Path('validation/cfs-vehicle.json'))
    a=p.parse_args();config=json.loads(a.configuration.read_text()) if a.configuration else {}
    procedure=json.loads(a.procedure.read_text()) if a.procedure else None
    result=run(a.seconds,config,a.navigation,a.enable_receiver,a.separate_at,procedure,a.attitude_cdu);a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(result,indent=2)+'\n')
    print('Completed and paused' if result['completed'] and result.get('all_computers_paused') else 'Stopped: '+result.get('error',result.get('cleanup_error','Pause unconfirmed')))
    return 0 if result['completed'] and result.get('all_computers_paused') else 1

if __name__=='__main__':raise SystemExit(main())

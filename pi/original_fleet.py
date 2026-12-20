"""Barrier-synchronized original computers; GPL-2.0-or-later.

Independent emulator processes share a logical clock. This is a test scheduler,
not a model of the electrical links or a host-real-time scheduler.
"""
import atexit
import copy
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from fractions import Fraction
import math
import re
import threading
from original_runtime import OriginalSession, PROGRAMS, AGS_SIGNALS
from lunar_environment import LunarEnvironment
from navigation_link import NavigationLink
from cdu_zero_link import CduZeroLink
from reference_frames import AttitudeCduLink

def seconds(value):
    if type(value) not in (int,float) or not math.isfinite(value):raise ValueError('Finite numeric time required')
    result=Fraction(str(value))
    if result.denominator>1000000:raise ValueError('Use at most six decimal places for time')
    return result

class OriginalFleet:
    def __init__(self):
        self.lock=threading.RLock();self.sessions={};self.states={}
        self.pool=ThreadPoolExecutor(max_workers=4,thread_name_prefix='apollo-clock')
        self.time=Fraction(0);self.fault=None;self.queue=[];self.sequence=0
        self.events=deque(maxlen=2048);self.applied=0;self.closed=False
        self.vehicle=None
        self.navigation=None
        self.cdu_zero=None
        self.attitude_cdu=None
        atexit.register(self.close)

    def close(self):
        with self.lock:
            failures=[]
            for name,session in list(self.sessions.items()):
                try:session.close()
                except Exception as error:failures.append(f'{name}: {error}')
                else:
                    atexit.unregister(session.close)
                    del self.sessions[name];self.states.pop(name,None)
            if failures:
                self.fault='Computer shutdown is incomplete: '+'; '.join(failures)
                raise ValueError(self.fault)
            self.sessions={};self.states={}
            if not self.closed:self.pool.shutdown(wait=True);self.closed=True

    def snapshot(self):
        return copy.deepcopy({'loaded':bool(self.sessions),'seconds':float(self.time),'fault':self.fault,
                'quantum_seconds':.001 if self.navigation else (.02 if self.vehicle else .1),'clock_tolerance_seconds':.001,
                'navigation':self.navigation.snapshot() if self.navigation else None,
                'cdu_zero':self.cdu_zero.snapshot() if self.cdu_zero else None,
                'attitude_cdu':self.attitude_cdu.snapshot() if self.attitude_cdu else None,
                'computers':self.states,'pending':[self.event_view(e) for e in self.queue],
                'events':list(self.events),'applied_events':self.applied,
                'omitted_events':max(0,self.applied-len(self.events)),
                'vehicle':self.vehicle.snapshot() if self.vehicle else None,
                'environment':'Nominal LM translation, accelerometer pulses and AGS engine discretes connected; full mission unvalidated' if self.vehicle else 'Independent original computers; electrical communications and spacecraft dynamics are not connected'})

    @staticmethod
    def event_view(e):return {**e,'at':float(e['at'])}

    def start(self):
        candidates={name:OriginalSession() for name in PROGRAMS}
        jobs={name:self.pool.submit(session.command,{'command':'load','program':name}) for name,session in candidates.items()}
        states={};errors=[]
        for name,job in jobs.items():
            try:states[name]=job.result()
            except Exception as exc:errors.append(f'{name}: {exc}')
        if errors:
            for session in candidates.values():session.close();atexit.unregister(session.close)
            raise ValueError('Unable to start synchronized bench: '+'; '.join(errors))
        for session in self.sessions.values():session.close();atexit.unregister(session.close)
        self.sessions=candidates;self.states=states;self.time=Fraction(0);self.fault=None
        self.queue=[];self.events.clear();self.applied=0;self.sequence=0
        self.vehicle=None
        self.navigation=None
        self.cdu_zero=None
        self.attitude_cdu=None
        return self.snapshot()

    def schedule(self,c):
        if len(self.queue)>=256:raise ValueError('At most 256 pending inputs are allowed')
        name=c.get('program');at=seconds(c.get('at'))
        if name not in self.sessions:raise ValueError('Choose a loaded original computer')
        if at<self.time or at>self.time+3600:raise ValueError('Input time must be from now to one hour ahead')
        if self.vehicle and (at*50).denominator!=1:raise ValueError('Connected model inputs must use 20 ms boundaries')
        command=c.get('input')
        if not isinstance(command,dict):raise ValueError('Input command object required')
        if self.attitude_cdu and (name=='Luminary210' and (command.get('command')=='shared_cdu' or
                command.get('command')=='sensor' and command.get('sensor')=='cdu') or
                name=='FP8' and (command.get('command')=='ags_signal' and command.get('signal') in ('theta','phi','psi') or
                command.get('command')=='input' and command.get('channel') in (0,1,2))):
            raise ValueError('Automatic attitude source owns both angle input paths')
        if self.vehicle and self.vehicle.asa_gyro is not None and name=='FP8' and (
                command.get('command')=='ags_signal' and command.get('signal') in ('p','q','r') or
                command.get('command')=='input' and command.get('channel') in (9,10,11)):
            raise ValueError('Automatic ASA gyro source owns angular-rate counters')
        # Reject unsupported commands before any clock or worker state changes.
        if command.get('command')=='shared_cdu':
            axis=command.get('axis');count=command.get('counts')
            if name!='Luminary210' or not self.navigation:
                raise ValueError('Shared CDU pulses require connected LM navigation')
            if axis not in ('x','y','z') or type(count)!=int or not -1000<=count<=1000:
                raise ValueError('Invalid shared CDU axis or pulse count')
            command={'command':'shared_cdu','axis':axis,'counts':count}
        elif command.get('command')=='sensor':
            if PROGRAMS[name][0]!='agc':raise ValueError('PIPA/CDU pulses require an AGC')
            sensor=command.get('sensor');axis=command.get('axis');count=command.get('counts')
            if sensor not in ('pipa','cdu') or axis not in ('x','y','z') or type(count)!=int or not -1000<=count<=1000:
                raise ValueError('Invalid sensor, axis or pulse count')
            rate=command.get('rate','slow')
            if rate not in ('slow','fast') or sensor!='cdu' and rate!='slow':raise ValueError('Fast rate requires IMU CDU')
            command={'command':'sensor','sensor':sensor,'axis':axis,'counts':count,**({'rate':rate} if rate!='slow' else {})}
        elif command.get('command')=='ags_signal':
            signal=command.get('signal');value=command.get('value')
            if name!='FP8' or signal not in AGS_SIGNALS or type(value)!=int or not (0<=value<=0o777777 if signal=='downlink' else -131072<=value<=131071):
                raise ValueError('Invalid AGS hardware signal')
            command={'command':'ags_signal','signal':signal,'value':value}
        elif command.get('command')=='deda_buffer':
            digits=command.get('digits')
            if name!='FP8' or not isinstance(digits,str) or not re.fullmatch('[0-7]{3}[01][0-9]{5}',digits):raise ValueError('Invalid buffered DEDA entry')
            command={'command':'deda_buffer','digits':digits}
        elif command.get('command')=='input':
            channel=command.get('channel');value=command.get('value')
            limits={'agc':(512,0o77777),'ags':(17,0o777777),'lvdc':(512,0o377777777)}
            ports,maximum=limits[PROGRAMS[name][0]]
            if type(channel)!=int or type(value)!=int or not 0<=channel<ports or not 0<=value<=maximum:
                raise ValueError('Input channel or word outside computer range')
            command={'command':'input','channel':channel,'value':value}
        else:raise ValueError('Only sensor pulses, AGS hardware signals or raw input words can be scheduled')
        self.sequence+=1
        self.queue.append({'id':self.sequence,'at':at,'program':name,'input':command})
        self.queue.sort(key=lambda e:(e['at'],e['id']))
        return self.snapshot()

    def apply_due(self):
        while self.queue and self.queue[0]['at']<=self.time:
            event=self.queue[0];name=event['program']
            try:
                command=event['input']
                if command['command']=='separate_stage' and name=='VEHICLE':
                    self.vehicle.separate()
                    self.vehicle.stage_events[-1]['command_source']='scenario schedule'
                elif command['command']=='shared_cdu':
                    if self.states[name]['channel12'] & 0o20:
                        raise ValueError('Shared CDU pulses are inhibited during common zero')
                    count=command['counts']
                    if count:
                        self.states[name]=self.sessions[name].command({'command':'sensor','sensor':'cdu',
                            'axis':command['axis'],'counts':count})
                        # Y=inner/theta, X=outer/phi, Z=middle/psi. A zero AGS
                        # packet resets its integrator, so zero-count events do nothing.
                        self.states['FP8']=self.sessions['FP8'].command({'command':'ags_signal',
                            'signal':{'x':'phi','y':'theta','z':'psi'}[command['axis']],'value':count})
                else:self.states[name]=self.sessions[name].command(command)
            except Exception as exc:
                self.fault=f'Input {event["id"]} failed on {name}: {exc}'
                raise ValueError(self.fault) from exc
            self.queue.pop(0);self.applied+=1
            self.events.append({**self.event_view(event),'actual_computer_seconds':float(self.time) if name=='VEHICLE' else self.states[name]['seconds']})

    def advance(self,value):
        delta=seconds(value)
        if not 0<delta<=10:raise ValueError('Advance must be greater than zero and at most 10 seconds')
        if self.vehicle and (delta*50).denominator!=1:raise ValueError('Connected model steps must use multiples of 20 ms')
        end=self.time+delta
        self.apply_due()
        while self.time<end:
            boundary=min(end,self.time+(Fraction(1,1000) if self.navigation else (Fraction(1,50) if self.vehicle else Fraction(1,10))))
            if self.queue:boundary=min(boundary,self.queue[0]['at'])
            step=float(boundary-self.time)
            if self.vehicle:
                try:
                    # Refresh echoes at the start of each 20 ms engine slice.
                    # Flight software still selects when and what to read.
                    self.vehicle.radar.bind_lgc(self.states['Luminary210'])
                    channel=self.states['Luminary210']['channel33']
                    channel=(channel|0o140)&~(0o40 if self.vehicle.radar.position==1 else 0o100)
                    if self.vehicle.radar.lgc_controlled:channel &= ~2
                    self.states['Luminary210']=self.sessions['Luminary210'].command({'command':'input','channel':0o33,'value':channel})
                    for reading in self.vehicle.radar_samples():
                        self.states['Luminary210']=self.sessions['Luminary210'].command(reading)
                    for axis,count in zip(('shaft','trunnion'),self.vehicle.radar.resolver_feedback(self.vehicle.elapsed)):
                        if count:self.states['Luminary210']=self.sessions['Luminary210'].command({'command':'radar_resolver','axis':axis,'counts':count})
                    signals=self.vehicle.step(step,self.states['FP8']['ports'][16],dict(self.states['Luminary210'],ags_ports=self.states['FP8']['ports'][:]) if getattr(self.vehicle,'ags_atca',None) is not None else self.states['Luminary210'])
                    if self.attitude_cdu and (boundary*50).denominator==1:
                        lm=self.states['Luminary210'];ags=self.states['FP8']
                        changes=self.attitude_cdu.plan(self.vehicle.attitude,self.vehicle.stable,
                            {'channel12':lm['channel12'],'cdu':lm['sensors']['cdu']},
                            {'angle_inputs':ags['input_ports'][:3]},float(boundary))
                        for axis,count in enumerate(changes):
                            if count:
                                self.states['Luminary210']=self.sessions['Luminary210'].command(
                                    {'command':'sensor','sensor':'cdu','axis':'xyz'[axis],'counts':count})
                                self.states['FP8']=self.sessions['FP8'].command(
                                    {'command':'ags_signal','signal':('phi','theta','psi')[axis],'value':count})
                        self.attitude_cdu.commit(changes)
                    for i,axis in enumerate('xyz'):
                        if signals['pipa'][i]:
                            remaining=signals['pipa'][i]
                            while remaining:
                                batch=max(-1000,min(1000,remaining))
                                self.states['Luminary210']=self.sessions['Luminary210'].command({'command':'sensor','sensor':'pipa','axis':axis,'counts':batch})
                                remaining-=batch
                        if signals['asa'][i]:
                            self.states['FP8']=self.sessions['FP8'].command({'command':'ags_signal','signal':'v'+axis,'value':signals['asa'][i]})
                    if 'asa_gyro' in signals:
                        for signal,count in zip(('p','q','r'),signals['asa_gyro']):
                            if not 0<=count<4096:raise ValueError('ASA gyro counter overflow')
                            self.states['FP8']=self.sessions['FP8'].command({'command':'ags_signal','signal':signal,'value':count})
                    # Active-low ascent-engine feedback; preserve unrelated discretes.
                    port=self.states['FP8']['input_ports'][4]
                    feedback=(port&~0o4000) if signals['engine_on'] else (port|0o4000)
                    if self.vehicle.ags_atca:
                        from ags_ces_contacts import feedback as ces_feedback
                        feedback=ces_feedback(port,self.states['Luminary210'],signals['engine_on'],self.vehicle.propulsion_detached,self.vehicle.ags_atca.mode)
                    if feedback!=port:self.states['FP8']=self.sessions['FP8'].command({'command':'input','channel':4,'value':feedback})
                except Exception as exc:
                    self.fault='Vehicle interface stopped: '+str(exc)
                    raise ValueError(self.fault) from exc
            # All processes start their slice before waiting for any result.
            jobs={name:self.pool.submit(session.command,{'command':'synchronize','seconds':step}) for name,session in self.sessions.items()}
            errors=[]
            for name,job in jobs.items():
                try:
                    state=job.result();self.states[name]=state
                    error=Fraction(state['cycles'],1)/PROGRAMS[name][2]-boundary
                    if state.get('failure') or not 0<=error<=Fraction(1,1000):errors.append(name+': emulator fault or clock outside requested boundary to +1 ms')
                except Exception as exc:errors.append(f'{name}: {exc}')
            if errors:
                self.fault='; '.join(errors)
                raise ValueError('Synchronized bench stopped: '+self.fault)
            self.time=boundary
            if self.navigation:
                try:
                    def reset_axis(axis):
                        self.states['FP8']=self.sessions['FP8'].command({'command':'ags_signal','signal':('theta','phi','psi')[axis],'value':0})
                    previous_zero=self.cdu_zero.assertions
                    self.cdu_zero.deliver(self.states['Luminary210'],boundary,reset_axis)
                    if self.attitude_cdu:
                        for _ in range(self.cdu_zero.assertions-previous_zero):self.attitude_cdu.reset()
                    for frame in self.sessions['Luminary210'].command({'command':'navigation_drain'})['frames']:
                        self.navigation.transmit(frame['word'],frame['cycle'])
                    def receive(word):
                        if not self.states['FP8']['downlink_ready']:return -2
                        self.states['FP8']=self.sessions['FP8'].command({'command':'ags_signal','signal':'downlink','value':word})
                        return 0
                    self.navigation.deliver(boundary,receive)
                except Exception as exc:
                    self.fault='Navigation link stopped: '+str(exc)
                    raise ValueError(self.fault) from exc
            self.apply_due()
        return self.snapshot()

    def command(self,c):
        if not isinstance(c,dict):raise ValueError('Command object required')
        with self.lock:
            name=c.get('command')
            if name=='state':return self.snapshot()
            if self.closed:raise ValueError('Synchronized bench has closed')
            if name=='load':return self.start()
            if not self.sessions:raise ValueError('Start the synchronized bench first')
            if self.fault:raise ValueError('Bench stopped after a fault; restart all computers to continue')
            if name=='connect_navigation':
                if self.time or self.navigation or self.queue:raise ValueError('Connect navigation immediately after restarting')
                self.states['Luminary210']=self.sessions['Luminary210'].command({'command':'navigation_enable'})
                self.cdu_zero=CduZeroLink()
                self.cdu_zero.deliver(self.states['Luminary210'],0,lambda axis:None)
                self.navigation=NavigationLink()
                return self.snapshot()
            if name=='request_navigation_receive':
                if not self.navigation:raise ValueError('Connect the navigation downlink first')
                if len(self.queue)>253:raise ValueError('Not enough input queue space')
                for delay,entry in ((2,{'command':'input','channel':5,'value':0o757777}),
                    (3.1,{'command':'input','channel':5,'value':0o777777}),
                    (4.2,{'command':'deda_buffer','digits':'414010000'})):
                    self.schedule({'program':'FP8','at':float(self.time+Fraction(str(delay))),'input':entry})
                return self.snapshot()
            if name=='request_cdu_zero':
                if not self.navigation:raise ValueError('Connect navigation before requesting common zero')
                if self.queue:raise ValueError('Finish or cancel pending inputs before starting the CDU zero procedure')
                # Original RSET, V40 N20, ENTER keypress/release sequence.
                for index,key in enumerate((18,17,4,16,31,2,16,28)):
                    at=self.time+Fraction(20+40*index,100)
                    for when,value in ((at,key),(at+Fraction(24,100),0)):
                        self.schedule({'program':'Luminary210','at':float(when),
                            'input':{'command':'input','channel':0o15,'value':value}})
                return self.snapshot()
            if name=='connect_vehicle':
                if self.time or self.vehicle or self.queue:raise ValueError('Connect the vehicle immediately after restart, before scheduling inputs')
                if isinstance(c.get('configuration'),dict) and 'imu_fine_torquer' in c['configuration']:
                    raise ValueError('Fine torquer requires PhysicalLmCoupling with cycle-timed output ownership')
                self.vehicle=LunarEnvironment(c.get('configuration',{}));return self.snapshot()
            if name=='connect_attitude_cdu':
                if self.time or self.queue or self.attitude_cdu or not self.vehicle or not self.navigation:
                    raise ValueError('Connect vehicle and navigation at time zero before enabling attitude CDU')
                self.attitude_cdu=AttitudeCduLink();return self.snapshot()
            if name=='staging_power':
                if not self.vehicle:raise ValueError('Connect a vehicle first')
                self.vehicle.staging_power(c.get('channel'),c.get('powered'))
                return self.snapshot()
            if name=='staging_contacts':
                if not self.vehicle:raise ValueError('Connect a vehicle first')
                self.vehicle.staging_command(*(c.get(k) for k in ('master_arm','stage_fire','ces_fire','abort_stage')))
                return self.snapshot()
            if name=='separate_stage':
                if not self.vehicle:raise ValueError('Connect a vehicle first')
                if any(e['program']=='VEHICLE' for e in self.queue):raise ValueError('Cancel the scheduled separation before releasing manually')
                self.vehicle.separate();return self.snapshot()
            if name=='schedule_stage':
                at=seconds(c.get('at'))
                if self.vehicle and self.vehicle.staging_sequence is not None:raise ValueError('Use EDS contacts instead of a scheduled direct release')
                if not self.vehicle or not self.vehicle.attached:raise ValueError('An attached stage is required')
                if at<self.time or at>self.time+3600 or (at*50).denominator!=1:
                    raise ValueError('Separation must use a future 20 ms boundary within one hour')
                if len(self.queue)>=256 or any(e['program']=='VEHICLE' for e in self.queue):
                    raise ValueError('Only one pending separation is allowed and queue space is required')
                self.sequence+=1
                self.queue.append({'id':self.sequence,'at':at,'program':'VEHICLE','input':{'command':'separate_stage'}})
                self.queue.sort(key=lambda e:(e['at'],e['id']))
                return self.snapshot()
            if name=='step':return self.advance(c.get('seconds',1))
            if name=='schedule':return self.schedule(c)
            if name=='cancel':
                identifier=c.get('id')
                if type(identifier)!=int or not any(e['id']==identifier for e in self.queue):raise ValueError('Unknown pending input')
                self.queue=[e for e in self.queue if e['id']!=identifier];return self.snapshot()
            raise ValueError('Unknown synchronized-bench command')

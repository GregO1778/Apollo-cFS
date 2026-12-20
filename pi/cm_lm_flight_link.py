"""Original CM/LM computers connected to the shared physical docking model.

Requires already initialized flight programs, frames, counters and epoch.
Synchronous stepping owns both output queues exclusively. A failed command or
sensor delivery latches a fault; CPU execution cannot be rolled back or retried.
Native callers can attach an isolated FP8 AGS or explicit callbacks. The cFS
bridge owns its AGS exclusively. AGS commands are sampled once per boundary.
"""
import math,hashlib,json
from guidance_pulse_delivery import deliver as deliver_counts
from fractions import Fraction
from navigation_link import NavigationLink
from reference_frames import gimbal_angles,multiply,rotate,vector
from rigid_body import cross
from run_csm_rcs_cfs_acceptance import feedback


class CmLmFlightLink:
    def __init__(self,cm,lm,plant,ags_feedback=None,*,cm_radar_target=None,ags_controls=None,ags=None,navigation=False):
        if cm.program!='Artemis072' or lm.program!='Luminary210':raise ValueError('Original CM and LM programs required')
        if not cm.wire_capture_enabled or not lm.wire_capture_enabled:raise ValueError('Exclusive CM and LM output capture required')
        if cm.hz!=lm.hz:raise ValueError('Common AGC clock required')
        handle=getattr(cm.lib,'_handle',None)
        if handle is not None and handle==getattr(lm.lib,'_handle',None):raise ValueError('Native AGCs require isolated workers, not shared engine globals')
        a=getattr(cm,'bridge',None);b=getattr(lm,'bridge',None)
        if (a is None)!=(b is None) or a is not b:raise ValueError('Shared cFS bridge or two native computers required')
        if a is not None and (cm.sequence!=lm.sequence or ags_feedback is not None or ags_controls is not None):raise ValueError('Shared cFS sequence and exclusive AGS feedback ownership required')
        if plant.cm.navigation is None:raise ValueError('Physical CM navigation feedback required')
        if cm.lib.cpu_cycles()!=lm.lib.cpu_cycles() or abs(plant.cm.seconds-cm.lib.cpu_cycles()/float(cm.hz))>1e-8:raise ValueError('Initialize computers and vehicles at a common epoch')
        states=(cm.status(),lm.status())
        if states[1]['channel12']&0o20:raise ValueError('Complete LM CDU zeroing before flight')
        nav=plant.cm.navigation
        if states[0]['channel12']&0o20 or nav.zero:raise ValueError('Complete CM CDU zeroing before flight')
        physical_cm=[math.trunc(x/(2*math.pi/32768))%32768 for x in gimbal_angles(multiply(plant.cm.body.attitude,nav.mount),nav.stable,middle_limit_rad=nav.middle_limit_rad)]
        if physical_cm!=[x%32768 for x in nav.cdu]:raise ValueError('Initialize CM physical CDU geometry before flight')
        if nav.pipa!=nav.delivered_pipa:raise ValueError('Pending CM feedback must be delivered before attachment')
        self.counts=[math.trunc(x/(2*math.pi/32768)) for x in gimbal_angles(plant.lm.attitude,plant.lm.stable)]
        if states[1]['sensors']['cdu']!=[x%32768 for x in self.counts]:raise ValueError('LM physical and computer CDU counts must agree')
        if states[0]['sensors']['cdu']!=[x%32768 for x in plant.cm.navigation.cdu]:raise ValueError('CM physical and computer CDU counts must agree')
        self.cm_radar_target=None
        if plant.lm.radar.external_target:
            if not isinstance(cm_radar_target,dict) or not {'location_body_m','provenance'}<=set(cm_radar_target) or set(cm_radar_target)-{'location_body_m','boresight_body','provenance'}:raise ValueError('Explicit CM radar target geometry required')
            if not isinstance(cm_radar_target['provenance'],str) or not cm_radar_target['provenance'].strip():raise ValueError('CM radar geometry provenance required')
            arm=vector(cm_radar_target['location_body_m'],3,'CM radar target offset')
            if math.hypot(*arm)>20:raise ValueError('CM radar target outside vehicle envelope')
            cooperative=bool(plant.lm.radar.acquisition and plant.lm.radar.acquisition.transponder)
            boresight=cm_radar_target.get('boresight_body')
            if cooperative:
                boresight=vector(boresight,3,'CM transponder boresight');length=math.hypot(*boresight)
                if not length:raise ValueError('Nonzero CM transponder boresight required')
                boresight=[x/length for x in boresight]
            elif boresight is not None:raise ValueError('Boresight requires cooperative radar link')
            self.cm_radar_target=dict(location_body_m=arm,boresight_body=boresight,provenance=cm_radar_target['provenance'])
        elif cm_radar_target is not None:raise ValueError('CM geometry requires externally owned radar target')
        self.cm=cm;self.lm=lm;self.plant=plant;self.bridge=a;self.ags_feedback=ags_feedback
        if ags_controls is not None and not callable(ags_controls):raise ValueError('AGS control provider must be callable')
        if ags is not None:
            if a is not None or ags_controls is not None or ags_feedback is not None:raise ValueError('Exclusive native AGS ownership required')
            if ags.program!='FP8' or ags.hz!=1024000:raise ValueError('Original FP8 AGS required')
            if abs(ags.lib.cpu_cycles()/float(ags.hz)-plant.lm.seconds)>.001:raise ValueError('Initialize AGS at common vehicle epoch')
        if type(navigation) is not bool:raise ValueError('Explicit navigation-link enable required')
        if navigation and a is None and ags is None:raise ValueError('Navigation requires an owned AGS receiver')
        self.navigation=NavigationLink() if navigation else None
        self.ags=ags
        if navigation:
            self._check_ags_angles()
            lm.command(dict(command='navigation_enable'))
        self.ags_controls=ags_controls;self.last_ags_controls=None
        self.fault=None;self.boundaries=0;self.last_signals=None;self.phase='ready'
        self.output_hashes={name:hashlib.sha256() for name in ('CM','LM')}

    def key(self,target,key):
        """Press/release one crew key while every vehicle and CPU keeps running.

        PRO changes only its active-low contact; other channel-32 contacts
        are retained. On failure execution latches off without replaying input.
        """
        from p27_inputs import KEYS
        if self.fault:raise ValueError(self.fault)
        if target not in ('CM','LM') or key not in (*KEYS,'PRO'):
            raise ValueError('Known CM/LM crew key required')
        computer=self.cm if target=='CM' else self.lm
        try:
            def deliver(pressed):
                self.phase='crew_input'
                result=(computer.lib.cpu_input_bit(0o32,13,0 if pressed else 1)
                        if key=='PRO' else computer.lib.cpu_input(0o15,KEYS[key] if pressed else 0))
                if result:raise ValueError('Crew key input rejected')
            deliver(True)
            for _ in range(10):self.step()
            deliver(False)
            for _ in range(5):self.step()
        except Exception as error:
            self.fault=str(error);raise
        return self.snapshot()

    def _read_ags_controls(self,state):
        seconds=self.plant.lm.seconds
        mode=self.plant.lm.engine_control
        if self.plant.lm.propulsion_detached and self.plant.lm.ascent_engine is not None:
            mode=self.plant.lm.ascent_engine.config['control']
        required=self.plant.lm.armed and (mode=='ags' or mode=='selected' and bool(state['channel30']&0o1000))
        if self.bridge is not None:
            packet=self.bridge.states['AGS']
            if packet['fault'] or not packet['paused']:raise ValueError('Healthy paused AGS required at paired boundary')
            if packet['step_sequence']!=self.cm.sequence or not 0<=packet['cycles']-self.cm.sequence*20480<=1024:raise ValueError('Fresh cFS AGS boundary required')
            ports=packet['state'].get('ports')
            if not isinstance(ports,list) or len(ports)<=16:raise ValueError('Complete AGS output telemetry required')
            word=ports[16];source='cfs'
        elif self.ags is not None:
            if abs(self.ags.lib.cpu_cycles()/float(self.ags.hz)-seconds)>.001:raise ValueError('Fresh native AGS boundary required')
            ports=self.ags.status()['ports'];word=ports[16];source='native FP8'
        elif self.ags_controls is not None:
            sample=self.ags_controls(seconds)
            if not isinstance(sample,dict) or set(sample)!={'seconds','discretes'}:raise ValueError('Timestamped AGS command sample required')
            stamp=sample['seconds']
            if type(stamp) not in (int,float) or not math.isfinite(stamp) or abs(stamp-seconds)>1e-8:raise ValueError('Fresh AGS command epoch required')
            word=sample['discretes'];source='native provider'
        elif required:raise ValueError('Selected armed AGS propulsion requires a live command provider')
        else:word=0o777777;source='inactive native fallback'
        if type(word) is not int or not 0<=word<=0o777777:raise ValueError('18-bit AGS output discrete word required')
        if getattr(self.plant.lm,'ags_atca',None) is not None:
            if self.bridge is None and self.ags is None:raise ValueError('ATCA requires an owned original AGS')
            state['ags_ports']=ports[:]
        self.last_ags_controls=dict(seconds=seconds,discretes=word,source=source)
        return word

    def _check_ags_angles(self):
        if self.navigation is None:return
        actual=(self.ags.status()['input_ports'][:3] if self.bridge is None
                else self.bridge.states['AGS']['state'].get('angle_inputs'))
        expected=[(self.counts[i]*4)&0o377774 for i in (1,0,2)]
        if actual!=expected:raise ValueError('AGS/PGNS angle counters differ; physical initialization required')

    def _ags_angle(self,axis,delta):
        # Shared CDU pulses: X/outer -> phi (1), Y/inner -> theta (0), Z -> psi (2).
        # A zero packet resets the AGS integrator; never send it for no motion.
        if self.navigation is None or not delta:return
        channel=(1,0,2)[axis];word=delta&0o777777
        if self.bridge is None:
            if self.ags.lib.cpu_port_packet(channel,word):raise ValueError('AGS angle pulse delivery rejected')
        else:self.bridge.command('AGS','ags_packet',channel,word)

    def _navigation(self,end):
        if self.navigation is None:return
        for frame in self.lm.command(dict(command='navigation_drain'))['frames']:
            if frame['cycle']>end:raise ValueError('Future navigation transmission rejected')
            self.navigation.transmit(frame['word'],frame['cycle'])
        def receive(word):
            if self.bridge is None:return self.ags.lib.cpu_port_packet(0o17,word)
            if not self.bridge.states['AGS']['state']['discrete_inputs']&0o200000:return -2
            self.bridge.command('AGS','ags_packet',0o17,word);return 0
        self.navigation.deliver(Fraction(end,1)/self.cm.hz,receive)

    def _ags(self,signals):
        if any(not -131072<=n<=131071 for n in signals['asa']):raise ValueError('AGS acceleration count overflow')
        if 'asa_gyro' in signals and any(not 0<=n<4096 for n in signals['asa_gyro']):raise ValueError('AGS gyro count overflow')
        if self.bridge is None:
            if self.ags is not None:
                for channel,n in zip((0o14,0o15,0o16),signals['asa']):
                    if self.ags.lib.cpu_port_packet(channel,n&0o777777):raise ValueError('AGS acceleration feedback rejected')
                for channel,n in zip((0o13,0o11,0o12),signals.get('asa_gyro',[])):
                    if self.ags.lib.cpu_port_packet(channel,n):raise ValueError('AGS gyro feedback rejected')
                port=self.ags.status()['input_ports'][4]
                value=self._ces_feedback(port,signals)
                if value!=port and self.ags.lib.cpu_input(4,value):raise ValueError('AGS engine feedback rejected')
            elif self.ags_feedback:self.ags_feedback(signals)
            return
        if getattr(self.cm,'bulk_asa_feedback',False):
            from cfs_asa_batch import deliver
            deliver(self.bridge,signals['asa'],signals.get('asa_gyro',[]))
        else:
            for axis,n in enumerate(signals['asa']):self.bridge.command('AGS','ags_packet',0o14+axis,n&0o777777)
            for channel,n in zip((0o13,0o11,0o12),signals.get('asa_gyro',[])):self.bridge.command('AGS','ags_packet',channel,n)
        port=self.bridge.states['AGS']['state']['discrete_inputs']
        value=self._ces_feedback(port,signals)
        if value!=port:self.bridge.command('AGS','input',4,value)

    def _ces_feedback(self,port,signals):
        model=self.plant.lm
        if not getattr(model,'ags_atca',None):return port&~0o4000 if signals['engine_on'] else port|0o4000
        from ags_ces_contacts import feedback
        return feedback(port,self.lm.status(),signals['engine_on'],model.propulsion_detached,model.ags_atca.mode)

    def step(self):
        if self.fault:raise ValueError(self.fault)
        try:
            self.phase='radar_inputs'
            start=self.cm.lib.cpu_cycles()
            if self.lm.lib.cpu_cycles()!=start:raise ValueError('Computer clocks diverged before paired step')
            state=self.lm.status()
            self._check_ags_angles()
            self.phase='ags_controls';ags_word=self._read_ags_controls(state)
            self.phase='radar_inputs'
            radar=self.plant.lm.radar
            if self.cm_radar_target is not None:
                body=self.plant.cm.body;arm=self.cm_radar_target['location_body_m']
                offset=rotate(body.attitude,arm);spin=rotate(body.attitude,cross(body.rate,arm))
                position=[p+x for p,x in zip(self.plant.cm.position,offset)]
                velocity=[v+x for v,x in zip(self.plant.cm.velocity,spin)]
                bore=self.cm_radar_target['boresight_body']
                radar.update_target(self.plant.cm.seconds,position,velocity,rotate(body.attitude,bore) if bore is not None else None)
            radar.bind_lgc(state)
            if radar.lgc_controlled:
                channel=(state['channel33']|0o140)&~(0o40 if radar.position==1 else 0o100)&~2
                if self.lm.lib.cpu_input(0o33,channel):raise ValueError('LM radar mode input rejected')
            for sample in self.plant.lm.radar_samples():
                if self.lm.lib.cpu_radar(sample['selection'],sample['word'],int(sample['good']),int(sample['high_scale'])):raise ValueError('LM radar input rejected')
            for address,count in zip((0o36,0o35),radar.resolver_feedback(self.plant.lm.seconds)):
                if count and self.lm.lib.cpu_radar_resolver(address,count):raise ValueError('LM radar resolver rejected')
            self.phase='computer_step';self.cm.advance(.02,ceil_boundary=True)
            if self.bridge is None:self.lm.advance(.02,ceil_boundary=True)
            else:
                # CM adapter has already stepped and checked all four apps.
                # Synchronize only the adapter's counter; never step twice.
                self.lm.sequence=self.cm.sequence
            if self.ags is not None:self.ags.advance(.02,ceil_boundary=True)
            end=self.cm.lib.cpu_cycles()
            if self.ags is not None and abs(self.ags.lib.cpu_cycles()/float(self.ags.hz)-end/float(self.cm.hz))>.001:raise ValueError('AGS clock diverged after paired step')
            if end!=self.lm.lib.cpu_cycles():raise ValueError('Computer clocks diverged after paired step')
            self.phase='output_capture';cm_rows=self.cm.command(dict(command='wire_drain'))['frames']
            lm_rows=self.lm.command(dict(command='wire_drain'))['frames']
            for name,rows in (('CM',cm_rows),('LM',lm_rows)):
                for row in rows:self.output_hashes[name].update((json.dumps(row,sort_keys=True,separators=(',',':'))+'\n').encode())
            self.phase='vehicle_propagation';signals=self.plant.propagate(cm_rows,lm_rows,state,start,end,float(self.cm.hz),ags_discretes=ags_word)
            def deliver(computer,address,kind):
                if computer.lib.cpu_pulse(address,kind):raise ValueError('Physical guidance sensor input rejected')
            self.phase='guidance_feedback';feedback(self.plant.cm,(end-start)/float(self.cm.hz),lambda a,k:deliver(self.cm,a,k),lambda a,n,p,m:deliver_counts(self.cm,a,n,p,m))
            for axis,n in enumerate(signals['pipa']):
                deliver_counts(self.lm,0o37+axis,n,0,2)
            for axis,angle in enumerate(gimbal_angles(self.plant.lm.attitude,self.plant.lm.stable)):
                target=math.trunc(angle/(2*math.pi/32768));delta=(target-self.counts[axis]+16384)%32768-16384
                if abs(delta)>math.ceil(6400*(end-start)/float(self.cm.hz)):raise ValueError('LM CDU hardware rate exceeded')
                deliver_counts(self.lm,0o32+axis,delta,0o21,0o23)
                self._ags_angle(axis,delta)
                self.counts[axis]=target
            self.phase='ags_feedback';self._ags(signals)
            self.phase='navigation_feedback';self._navigation(end);self.last_signals=signals;self.boundaries+=1;self.phase='ready'
            return signals
        except Exception as error:
            self.fault=str(error);raise

    def snapshot(self):
        return dict(navigation=self.navigation.snapshot() if self.navigation else None,ags_cycles=self.ags.lib.cpu_cycles() if self.ags is not None else None,ags_control_sample=self.last_ags_controls,cm_radar_target=self.cm_radar_target,boundaries=self.boundaries,fault=self.fault,phase=self.phase,backend='cfs' if self.bridge is not None else 'native',
                    ags_feedback_connected=self.bridge is not None or self.ags is not None or self.ags_feedback is not None,
                    output_sha256={name:h.hexdigest() for name,h in self.output_hashes.items()},
                    cm_cycles=self.cm.lib.cpu_cycles(),lm_cycles=self.lm.lib.cpu_cycles(),
                    original_rendezvous_validated=False)

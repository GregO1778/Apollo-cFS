"""Original FP8 attitude-error outputs through an estimated ATCA jet allocator.

FP8 EROUT/4K21 scales Ex/Ey/Ez by .26179938 rad; yaAGS 6001/2/4 masks
low eight bits. EROUT preserves the sign in MS and adds the absolute scaled
magnitude: these outputs are sign-magnitude, unlike ordinary AEA arithmetic.
Optional nominal pulse acceleration prevents minimum-hold quantization from
commanding a pulse that increases a small rate error. The estimate is supplied
explicitly, never inferred from live truth or substituted for a gyro sample.
Rate damping, deadband, pulse timing and allocation are explicit
engineering estimates, not a recovered analog ATCA circuit calibration.
"""
import copy,itertools,math
from rigid_body import cross

class AgsAtca:
    def __init__(self,c):
        fields={'powered','failed','position_gain_s_inv','rate_deadband_rad_s','minimum_hold_s','axis_signs','provenance'}
        if not isinstance(c,dict) or set(c)-{'dead_band_switch','mode_control','manual_rate_rad_s','translation_control','mode_fault','output_faults','pulse_acceleration_rad_s2'}!=fields or any(type(c[k]) is not bool for k in ('powered','failed')):raise ValueError('Complete ATCA circuit configuration required')
        for k in ('position_gain_s_inv','rate_deadband_rad_s','minimum_hold_s'):
            if type(c[k]) not in (int,float) or not math.isfinite(c[k]) or c[k]<=0:raise ValueError('Positive ATCA gain/timing required')
        if not isinstance(c['axis_signs'],list) or len(c['axis_signs'])!=3 or any(type(x) is not int or x not in (-1,1) for x in c['axis_signs']):raise ValueError('Three explicit axis polarities required')
        if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('ATCA provenance required')
        if c.get('mode_control','attitude_hold') not in ('attitude_hold','auto'):raise ValueError('Explicit AGS mode control required')
        if type(c.get('manual_rate_rad_s',.1)) not in (int,float) or not math.isfinite(c.get('manual_rate_rad_s',.1)) or c.get('manual_rate_rad_s',.1)<=0:raise ValueError('Positive manual rate estimate required')
        if type(c.get('translation_control',False)) is not bool:raise ValueError('Explicit translation-control selection required')
        if c.get('mode_fault','none') not in ('none','stuck_auto','stuck_attitude_hold'):raise ValueError('Known AGS mode contact fault required')
        if 'pulse_acceleration_rad_s2' in c:
            pulse=c['pulse_acceleration_rad_s2']
            if not isinstance(pulse,list) or len(pulse)!=3 or any(type(a) not in (int,float) or not math.isfinite(a) or a<=0 for a in pulse):raise ValueError('Three positive finite nominal pulse accelerations required')
        self.validate_output_faults(c.get('output_faults',{}))
        self.delivered_words=[0,0]
        if c.get('dead_band_switch','MAX') not in ('MIN','MAX'):raise ValueError('ATCA DEAD BAND switch must be MIN or MAX')
        self.config=copy.deepcopy(c);self.until=0.;self.words=[0,0];self.error=[0.,0.,0.];self.demands=[0.,0.,0.];self.transitions=0;self.power_events=[];self.last_seconds=0.

    @staticmethod
    def validate_output_faults(faults):
        if not isinstance(faults,dict) or set(faults)-{'stuck_on','stuck_off'}:raise ValueError('Known ATCA output fault masks required')
        for masks in faults.values():
            if not isinstance(masks,list) or len(masks)!=2 or any(type(w) is not int or not 0<=w<=255 for w in masks):raise ValueError('Two eight-bit ATCA output fault masks required')
        if any(a&b for a,b in zip(faults.get('stuck_on',[0,0]),faults.get('stuck_off',[0,0]))):raise ValueError('Contradictory ATCA output contact faults')

    def set_output_faults(self,faults,seconds):
        self.validate_output_faults(faults)
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<self.last_seconds:raise ValueError('Monotone ATCA fault boundary required')
        self.config['output_faults']=copy.deepcopy(faults);self.last_seconds=seconds

    def deliver(self,available=True):
        faults=self.config.get('output_faults',{})
        self.delivered_words=[((w|on)&~off) if available else 0 for w,on,off in zip(self.words,faults.get('stuck_on',[0,0]),faults.get('stuck_off',[0,0]))]
        return self.delivered_words[:]

    @property
    def mode(self):
        fault=self.config.get('mode_fault','none')
        return fault.removeprefix('stuck_') if fault!='none' else self.config.get('mode_control','attitude_hold')

    def set_power(self,powered,seconds):
        if type(powered) is not bool or type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<self.last_seconds:raise ValueError('Boolean ATCA supply at a monotone finite boundary required')
        self.last_seconds=seconds
        if powered==self.config['powered']:return
        self.config['powered']=powered
        if not powered:
            if any(self.words):self.transitions+=1
            self.words=[0,0];self.delivered_words=[0,0];self.until=seconds
        self.power_events.append(dict(seconds=seconds,event='atca_power_restored' if powered else 'atca_power_lost'))

    def commands(self,seconds,ports,rate,jets,selected,channel32,input31=None):
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<self.last_seconds:raise ValueError('Monotone finite ATCA boundary required')
        self.last_seconds=seconds
        if type(selected) is not bool:raise ValueError('Explicit AGS ownership required')
        if not selected or not self.config['powered'] or self.config['failed']:
            self.words=[0,0];self.until=seconds;return self.deliver(False)
        if not isinstance(ports,list) or len(ports)!=17 or any(type(w) is not int or not 0<=w<=0o777777 for w in ports):raise ValueError('Fresh complete FP8 ports required for ATCA')
        if not isinstance(rate,list) or len(rate)!=3 or any(type(x) not in (int,float) or not math.isfinite(x) for x in rate):raise ValueError('Finite physical rate-gyro sample required')
        self.error=[(-(w&0o377777) if w&0o400000 else w)*.26179938/131072 for w in ports[8:11]]
        # LMA790-3 LM10+, p. 175. Limit the error path before RGA feedback.
        # Body axes are roll, pitch, yaw. Out-of-detent ACA overrides below.
        target=[s*self.config['position_gain_s_inv']*e for s,e in zip(self.config['axis_signs'],self.error)]
        if self.config.get('dead_band_switch','MAX')=='MIN':
            target=[max(-limit,min(limit,v)) for v,limit in zip(target,map(math.radians,(5,10,5)))]
        self.demands=[v-r for v,r in zip(target,rate)]
        if input31 is not None:
            if type(input31) is not int or not 0<=input31<=0o77777:raise ValueError('Fresh RHC contacts required')
            if self.mode=='attitude_hold' and not input31&0o40000:
                directions=[int(not input31&(1<<(a-1)))-int(not input31&(1<<(b-1))) for a,b in ((5,6),(1,2),(3,4))]
                self.demands=[d*self.config.get('manual_rate_rad_s',.1)-r for d,r in zip(directions,rate)]
        # HSI-209589 p.95. Project the wide attitude band into the
        # rate units, retaining independent gyro damping. An out-of-detent ACA has a separate command path.
        manual=self.mode=='attitude_hold' and input31 is not None and not input31&0o40000
        if self.config.get('dead_band_switch')=='MAX' and not manual:
            width=math.radians(5)*self.config['position_gain_s_inv']
            target=[math.copysign(max(0.,abs(v)-width),v) for v in target]
            self.demands=[v-r for v,r in zip(target,rate)]
        pulse=self.config.get('pulse_acceleration_rad_s2')
        if pulse is not None:
            self.demands=[0. if abs(d)<=max(self.config['rate_deadband_rad_s'],.5*self.config['minimum_hold_s']*a) else d for d,a in zip(self.demands,pulse)]
            # At a saturated automatic target, reject an outward pulse
            # predicted to exceed the handbook limit over the minimum hold.
            if self.mode=='auto' and self.config.get('dead_band_switch')=='MIN':
                for axis,limit in enumerate(map(math.radians,(5,10,5))):
                    demand=self.demands[axis]
                    if abs(target[axis])==limit and demand*target[axis]>0 and abs(demand)<pulse[axis]*self.config['minimum_hold_s']:
                        self.demands[axis]=0.
        if seconds+1e-12<self.until:return self.deliver()
        words=[0,0]
        available=[j for j in jets if not ('crew_disable_bit' in j and not channel32&(1<<(j['crew_disable_bit']-1)))]
        if self.config.get('translation_control',False):
            if type(input31) is not int or not 0<=input31<=0o77777:raise ValueError('Fresh THC contacts required')
            translation=[int(not input31&(1<<(p-1)))-int(not input31&(1<<(n-1))) for p,n in ((7,8),(9,10),(11,12))]
            # Crew translation priority: attitude allocation may not cancel ullage.
            available=[j for j in available if all(d*j['direction_body'][axis]>=0 for axis,d in enumerate(translation))]
        # A depleted ascent stage has a large axial translation lever arm.
        # Resolve concurrent AUTO torque and ullage as one valve union when
        # the finite-pulse model is selected, just as for manual translation.
        if (pulse is not None and self.config.get('translation_control',False)
                and any(translation) and self.mode=='auto' and getattr(self,'joint_ullage',False)):
            from ags_coupled_allocator import allocate
            words=allocate(available,translation,self.demands,self.config['rate_deadband_rad_s'])
            if words!=self.words:self.transitions+=1
            self.words=words;self.until=seconds+self.config['minimum_hold_s'];return self.deliver()
        if (pulse is not None and self.config.get('translation_control',False) and not any(translation)
                and self.mode=='attitude_hold' and input31 is not None and not input31&0o40000):
            from ags_coupled_allocator import allocate
            words=allocate(available,translation,self.demands,self.config['rate_deadband_rad_s'])
            if words!=self.words:self.transitions+=1
            self.words=words;self.until=seconds+self.config['minimum_hold_s'];return self.deliver()
        if (self.config.get('translation_control',False) and any(translation)
                and self.mode=='attitude_hold' and input31 is not None
                and not input31&0o40000 and any(directions)):
            from ags_coupled_allocator import allocate
            words=allocate(available,translation,self.demands,self.config['rate_deadband_rad_s'])
            if words!=self.words:self.transitions+=1
            self.words=words;self.until=seconds+self.config['minimum_hold_s'];return self.deliver()
        for axis,demand in enumerate(self.demands):
            if abs(demand)<=self.config['rate_deadband_rad_s']:continue
            direction=1 if demand>0 else -1;candidates=[]
            for a,b in itertools.combinations(available,2):
                force=[a['thrust_n']*x+b['thrust_n']*y for x,y in zip(a['direction_body'],b['direction_body'])]
                ta=cross(a['location_body_m'],[a['thrust_n']*x for x in a['direction_body']]);tb=cross(b['location_body_m'],[b['thrust_n']*x for x in b['direction_body']])
                torque=[x+y for x,y in zip(ta,tb)]
                if direction*torque[axis]<=0:continue
                # Combining individually balanced couples can share a valve.
                # The union then loses force balance: a valve cannot fire twice.
                # Preserve force balance on every uncommanded translation axis.
                if self.config.get('translation_control',False):
                    union=[j for j in available if j is a or j is b or words[j['channel']-5]&(1<<(j['bit']-1))]
                    net=[sum(j['thrust_n']*j['direction_body'][k] for j in union) for k in range(3)]
                    if any(abs(v)>1e-7 for k,v in enumerate(net) if not translation[k]):continue
                score=direction*torque[axis]-sum(abs(torque[i]) for i in range(3) if i!=axis)-math.hypot(*force)
                candidates.append((score,a,b))
            if candidates:
                score,a,b=max(candidates,key=lambda x:x[0])
                if score>0:
                    for j in (a,b):words[j['channel']-5]|=1<<(j['bit']-1)
        if self.config.get('translation_control',False):
            if type(input31) is not int or not 0<=input31<=0o77777:raise ValueError('Fresh THC contacts required')
            # Luminary channel 31 bits 7..12, active low. Opposite contacts cancel.
            # Pair selection is an explicit force/torque allocation estimate.
            for axis,(positive,negative) in enumerate(((7,8),(9,10),(11,12))):
                direction=int(not input31&(1<<(positive-1)))-int(not input31&(1<<(negative-1)))
                if not direction:continue
                candidates=[]
                for a,b in itertools.combinations(available,2):
                    force=[a['thrust_n']*x+b['thrust_n']*y for x,y in zip(a['direction_body'],b['direction_body'])]
                    ta=cross(a['location_body_m'],[a['thrust_n']*x for x in a['direction_body']]);tb=cross(b['location_body_m'],[b['thrust_n']*x for x in b['direction_body']])
                    torque=[x+y for x,y in zip(ta,tb)]
                    score=direction*force[axis]-sum(abs(force[j]) for j in range(3) if j!=axis)-math.hypot(*torque)
                    candidates.append((score,a,b))
                if candidates:
                    score,a,b=max(candidates,key=lambda x:x[0])
                    if score>0:
                        for j in (a,b):words[j['channel']-5]|=1<<(j['bit']-1)
        if words!=self.words:self.transitions+=1
        self.words=words;self.until=seconds+self.config['minimum_hold_s'];return self.deliver()

    def snapshot(self):
        return dict(**({'commanded_jet_words':self.words[:]} if self.config.get('output_faults') else {}),**({'effective_mode':self.mode} if self.config.get('mode_fault','none')!='none' else {}),**({'power_events':copy.deepcopy(self.power_events)} if self.power_events else {}),error_rad=self.error[:],rate_demands_rad_s=self.demands[:],jet_words=self.delivered_words[:],hold_until_s=self.until,
            transitions=self.transitions,configuration=copy.deepcopy(self.config),flight_calibrated=False)


def estimate():
    return dict(powered=True,failed=False,position_gain_s_inv=.25,rate_deadband_rad_s=.002,minimum_hold_s=.04,axis_signs=[1,1,1],mode_control='attitude_hold',manual_rate_rad_s=.1,
        provenance='FP8 EROUT scale and yaAGS output registers; PD damping, jet allocation and hold are documented engineering estimates')

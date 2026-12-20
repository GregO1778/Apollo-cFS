"""Estimated S-II longitudinal mode, helium suppression and backup CECO.

NASA TM X-69534 section 8.3 specifies three vibration sensors, two-out-of-three
voting and cutoff arming. AS-512 selects two arm and helium channels plus the
accumulator bleed valve. Modal parameters, sensor threshold/faults and helium
flow/storage below are explicit engineering estimates, not flight calibration.
Internal modal motion does not add external force to the vehicle COM.
"""
import copy,math
COMMANDS={0o5:('arm1',True),0o135:('arm2',True),0o152:('helium1',True),0o146:('helium2',True),0o166:('bleed_open',False)}
class SiiPogo:
    def __init__(self,c):
        nums={'frequency_hz','modal_mass_kg','force_coupling','baseline_tau_s','dry_damping','wet_damping','threshold_g','required_gas_kg','initial_gas_kg','bottle_gas_kg','flow_kg_s','bleed_kg_s'}
        if not isinstance(c,dict) or set(c)!=nums|{'powered','failed_contacts','sensor_faults','provenance'}:raise ValueError('Complete POGO definition required')
        for k in nums:
            if type(c[k]) not in (int,float) or not math.isfinite(c[k]) or c[k]<=0:raise ValueError('Positive finite POGO parameters required')
        if c['frequency_hz']>=25 or c['dry_damping']>c['wet_damping'] or c['wet_damping']>1:raise ValueError('Resolved mode and bounded damping required')
        if type(c['powered']) is not bool or not isinstance(c['failed_contacts'],list) or len(set(c['failed_contacts']))!=len(c['failed_contacts']) or any(n not in ('arm1','arm2','helium1','helium2','bleed') for n in c['failed_contacts']):raise ValueError('Explicit power/known unique failed contacts required')
        if not isinstance(c['sensor_faults'],list) or len(c['sensor_faults'])!=3 or any(n not in ('healthy','low','high') for n in c['sensor_faults']):raise ValueError('Three explicit sensor states required')
        if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('POGO provenance required')
        self.config=copy.deepcopy(c);self.seconds=0.;self.contacts=dict(arm1=False,arm2=False,helium1=False,helium2=False,bleed_open=True);self.gas=c['initial_gas_kg'];self.bottle=c['bottle_gas_kg'];self.leaked=0.;self.q=0.;self.rate=0.;self.baseline=0.;self.acceleration_g=0.;self.sensors=[False]*3;self.cutoff=False;self.events=[]
    def command(self,address,seconds):
        if type(address) is not int or address not in COMMANDS:return False
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or abs(seconds-self.seconds)>1e-8:raise ValueError('POGO contacts require current epoch')
        name,value=COMMANDS[address]
        if self.config['powered'] and name not in self.config['failed_contacts'] and not(name=='bleed_open' and 'bleed' in self.config['failed_contacts']):self.contacts[name]=value
        self.events.append(dict(seconds=seconds,address=address,contact=name,actual=self.contacts[name]));return True
    def advance(self,seconds,center_thrust_n):
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or not self.seconds<=seconds<=self.seconds+.02000001:raise ValueError('POGO requires monotone 20 ms slice')
        if type(center_thrust_n) not in (int,float) or not math.isfinite(center_thrust_n) or center_thrust_n<0:raise ValueError('Physical center-engine force required')
        c=self.config;dt=seconds-self.seconds;omega=2*math.pi*c['frequency_hz'];n=max(1,math.ceil(dt/.001));h=dt/n
        for _ in range(n):
            moved=min(self.bottle,c['flow_kg_s']*h*sum(self.contacts[k] for k in ('helium1','helium2')),max(0.,c['required_gas_kg']-self.gas)) if c['powered'] else 0.
            self.bottle-=moved;self.gas+=moved;leak=min(self.gas,c['bleed_kg_s']*h) if self.contacts['bleed_open'] else 0.;self.gas-=leak;self.leaked+=leak
            self.baseline+=(center_thrust_n-self.baseline)*(-math.expm1(-h/c['baseline_tau_s']))
            damping=c['dry_damping']+(c['wet_damping']-c['dry_damping'])*min(1.,self.gas/c['required_gas_kg'])
            force=c['force_coupling']*(center_thrust_n-self.baseline)/c['modal_mass_kg']
            def acceleration(q,v):return force-2*damping*omega*v-omega*omega*q
            a=acceleration(self.q,self.rate);midq=self.q+self.rate*h/2;midv=self.rate+a*h/2
            self.q+=midv*h;self.rate+=acceleration(midq,midv)*h
            self.acceleration_g=acceleration(self.q,self.rate)/9.80665
            self.sensors=[fault=='high' or fault=='healthy' and abs(self.acceleration_g)>=c['threshold_g'] for fault in c['sensor_faults']]
            if c['powered'] and (self.contacts['arm1'] or self.contacts['arm2']) and sum(self.sensors)>=2 and not self.cutoff:
                self.cutoff=True;self.events.append(dict(seconds=self.seconds+h,event='pogo_backup_cutoff',sensors=self.sensors[:],acceleration_g=self.acceleration_g))
            self.seconds+=h
        self.seconds=seconds
    def snapshot(self):return dict(seconds=self.seconds,contacts=dict(self.contacts),gas_kg=self.gas,bottle_gas_kg=self.bottle,leaked_gas_retained_kg=self.leaked,mode_displacement_m=self.q,mode_rate_m_s=self.rate,acceleration_g=self.acceleration_g,sensors=self.sensors[:],cutoff=self.cutoff,events=copy.deepcopy(self.events),configuration=copy.deepcopy(self.config),flight_calibrated=False)
def estimate():return dict(frequency_hz=16.,modal_mass_kg=2000.,force_coupling=.01,baseline_tau_s=.5,dry_damping=.02,wet_damping=.2,threshold_g=5.,required_gas_kg=.01,initial_gas_kg=.01,bottle_gas_kg=.5,flow_kg_s=.01,bleed_kg_s=.0001,powered=True,failed_contacts=[],sensor_faults=['healthy']*3,provenance='NASA TM X-69534 8.3 two-of-three armed backup CECO; AS-512 selector identities; 16 Hz single-mode response, all modal/gas values and 5 g threshold are documented engineering estimates')

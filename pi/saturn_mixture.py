"""Selector-driven S-II mixture operating points.

GFP_DATA_PACK TB3/TB3A specifies high 5.5 and low 4.8 commands. Actual
thrust/flow and transition response are caller data, never inferred calibration.
Redundant commands select the same mode. Optional supply loss or a failed valve
holds its physical position; this fail-in-place policy is an engineering estimate.
"""
import copy, math

COMMANDS={0o153:'high',0o71:'high',0o124:'low',0o133:'low'}
SIVB_POWER_COMMANDS={0o35:True,0o77:False}
SIVB_COMMANDS={0o2:'low',0o117:'low',0o55:'high',0o36:'high'}
FIELDS={'engine_thrust_n','engine_flow_kg_s','mixture_ratio'}

class MixtureControl:
    def __init__(self,config,stage='SII'):
        if stage not in ('SII','SIVB'):raise ValueError('Mixture stage must be S-II or S-IVB')
        self.stage=stage;self.commands=COMMANDS if stage=='SII' else SIVB_COMMANDS
        if not isinstance(config,dict) or set(config)-{'hardware','pu_power'}!={'initial','high','low','transition_s','provenance'}:
            raise ValueError('Complete mixture-control configuration required')
        if config['initial'] not in ('high','low') or not isinstance(config['provenance'],str) or not config['provenance'].strip():
            raise ValueError('Mixture mode and provenance required')
        for name in ('high','low'):
            if not isinstance(config[name],dict) or set(config[name])!=FIELDS:raise ValueError('Complete mixture operating point required')
            for x in config[name].values():
                if type(x) not in (int,float) or not math.isfinite(x) or x<=0:raise ValueError('Positive finite mixture operating point required')
        t=config['transition_s']
        if type(t) not in (int,float) or not math.isfinite(t) or t<=0:raise ValueError('Positive finite mixture transition required')
        hardware=config.get('hardware',dict(powered=True,failed=False))
        if not isinstance(hardware,dict) or set(hardware)!={'powered','failed'} or any(type(x) is not bool for x in hardware.values()):raise ValueError('Explicit mixture supply and valve-failure state required')
        self.pu_power=None
        if 'pu_power' in config:
            power=config['pu_power']
            if stage!='SIVB' or not isinstance(power,dict) or set(power)!={'enabled','failed','provenance'} or any(type(power[k]) is not bool for k in ('enabled','failed')) or not isinstance(power['provenance'],str) or not power['provenance'].strip():
                raise ValueError('Explicit S-IVB PU power state, failure and provenance required')
            self.pu_power=copy.deepcopy(power)
        self.hardware=copy.deepcopy(hardware)
        self.config=copy.deepcopy(config);self.mode=config['initial'];self.low_fraction=float(self.mode=='low');self.seconds=0.;self.events=[]

    def command(self,address,seconds):
        if type(address) is not int:return False
        if self.pu_power is not None and address in SIVB_POWER_COMMANDS:
            self._time(seconds)
            # Source identifies the combined inverter/DC command. The retained
            # command and fail-in-place valve response are engineering estimates;
            # failed supply cannot be repaired by an ON selector.
            self.pu_power['enabled']=SIVB_POWER_COMMANDS[address]
            self.events.append(dict(seconds=seconds,address=address,pu_enabled=self.pu_power['enabled']))
            return True
        if address not in self.commands:return False
        self._time(seconds)
        self.mode=self.commands[address]
        self.events.append(dict(seconds=seconds,address=address,mode=self.mode))
        return True

    def _time(self,seconds):
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<self.seconds:raise ValueError('Monotone finite mixture time required')
        if abs(seconds-self.seconds)>1e-9:raise ValueError('Advance mixture to exact selector time first')

    def advance(self,seconds,powered=True):
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<self.seconds:raise ValueError('Monotone finite mixture time required')
        if type(powered) is not bool:raise ValueError('Explicit pneumatic-power state required')
        if not powered or not self.hardware['powered'] or self.hardware['failed'] or (self.pu_power is not None and (not self.pu_power['enabled'] or self.pu_power['failed'])):
            self.seconds=seconds;return self.operating_point()
        dt=seconds-self.seconds;target=float(self.mode=='low');tau=self.config['transition_s']
        start=self.low_fraction
        self.low_fraction=target+(start-target)*math.exp(-dt/tau)
        # Interval mean for thrust and mass flow. Fuel/oxidizer integrals are
        # evaluated by the propulsion integrator with bounded substeps.
        mean=target+(start-target)*(-math.expm1(-dt/tau))*tau/dt if dt else start
        self.seconds=seconds
        return self.operating_point(mean)

    def set_power(self,powered):
        if type(powered) is not bool:raise ValueError('Explicit mixture power required')
        self.hardware['powered']=powered

    def operating_point(self,fraction=None):
        x=self.low_fraction if fraction is None else fraction
        return {k:self.config['high'][k]*(1-x)+self.config['low'][k]*x for k in FIELDS}

    def snapshot(self):
        return dict(**({'pu_power':copy.deepcopy(self.pu_power)} if self.pu_power is not None else {}),**({'hardware':copy.deepcopy(self.hardware)} if 'hardware' in self.config else {}),stage=self.stage,mode=self.mode,low_fraction=self.low_fraction,seconds=self.seconds,operating_point=self.operating_point(),events=copy.deepcopy(self.events),configuration=copy.deepcopy(self.config),flight_calibration_verified=False)

def add_mission_estimate(vehicle):
    """Use propulsion-report anchors; do not fit any trajectory measurement."""
    import hashlib,json
    from pathlib import Path
    root=Path(__file__).resolve().parent
    record=json.loads((root/'references/as512-sii-mainstage-source.json').read_text())
    source=root/record['source_file']
    if hashlib.sha256(source.read_bytes()).hexdigest()!=record['sha256']:raise ValueError('S-II propulsion source changed')
    s=vehicle['propulsion']['stages']['SII']
    if 'mixture_control' in s:raise ValueError('Mixture control already configured')
    a=record['published'];lbf=4.4482216152605;lbm=.45359237
    high=dict(engine_thrust_n=a['high_total_thrust_lbf']*lbf/5,engine_flow_kg_s=a['high_total_flow_lbm_s']*lbm/5,mixture_ratio=5.5)
    low_thrust=a['four_engine_low_thrust_lbf']*lbf/4
    low=dict(engine_thrust_n=low_thrust,engine_flow_kg_s=low_thrust/(421.6*9.80665),mixture_ratio=4.8)
    # Equal engines and constant low-mode Isp are explicit estimates. No
    # postflight trajectory positions/velocities enter these values.
    s.update(high)
    for e in s.get('engines',[]):e.update(high)
    s['mixture_control']=dict(initial='low',high=high,low=low,transition_s=.5,
        provenance='NASA TM X-69534 p6-3 reconstructed high total thrust/flow and four-engine low thrust; estimated equal split, constant 421.6 s low Isp, 0.5 s transition; GFP high5.5/low4.8 selectors; initial low per report section6.6; no trajectory fitting')
    vehicle['provenance']+='; source-anchored S-II EMR candidate with documented response/flow estimates'
    return record

def add_sivb_mission_estimate(vehicle):
    """Calibrate integral responses to propulsion measurements, not trajectory."""
    import hashlib,json
    from pathlib import Path
    root=Path(__file__).resolve().parent;record=json.loads((root/'references/as512-sivb-performance-source.json').read_text())
    if hashlib.sha256((root/record['source_file']).read_bytes()).hexdigest()!=record['sha256']:raise ValueError('S-IVB performance source changed')
    stages=vehicle['propulsion']['stages'];s=stages['SIVB']
    if 'mixture_control' in s:raise ValueError('S-IVB mixture already configured')
    a=record['published'];lbm=.45359237;lbf=4.4482216152605
    flow=(a['fuel_flow_lbm_s']+a['oxidizer_flow_lbm_s'])*lbm
    high=dict(engine_thrust_n=a['thrust_lbf']*lbf,engine_flow_kg_s=flow,mixture_ratio=a['oxidizer_flow_lbm_s']/a['fuel_flow_lbm_s'])
    low_flow=a['fuel_flow_lbm_s']*lbm*(1+4.5)
    low=dict(engine_thrust_n=low_flow*high['engine_thrust_n']/flow,engine_flow_kg_s=low_flow,mixture_ratio=4.5)
    duration=a['start_integral_duration_s'];desired=a['start_integral_lbf_s']/a['thrust_lbf']
    lo,hi=1e-6,100.
    for _ in range(80):
        tau=(lo+hi)/2;integral=duration+tau*math.expm1(-duration/tau)
        if integral>desired:lo=tau
        else:hi=tau
    rise=(lo+hi)/2;fall=a['cutoff_integral_lbf_s']/a['thrust_lbf']
    s.update(high,rise_s=rise,fall_s=fall,ignition_delay_s=3.)
    for e in s.get('engines',[]):e.update(high,rise_s=rise,fall_s=fall)
    s['mixture_control']=dict(initial='high',high=high,low=low,transition_s=.5,
        provenance='AS-512 Table7-1 first-burn thrust and component flows; estimated open4.5 constant fuel flow/Isp and0.5s valve response; pneumatic-power hold from report7.9; no trajectory fitting')
    # S-II ESC+1 s valve opening and 90% thrust by ESC+3.3 s, p6-3.
    sii=stages['SII'];sii['ignition_delay_s']=1.;sii['rise_s']=2.3/math.log(10)
    for e in sii.get('engines',[]):e['rise_s']=sii['rise_s']
    vehicle['provenance']+='; J-2 performance anchors with fitted integral response and estimated ignition/valve dynamics'
    return record

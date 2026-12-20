"""Estimated APS spatial relay/controller with physical shared-tank jets.

SA-507 manual section 6 describes three 150-lbf attitude jets per module,
roll control during S-IVB burn, all axes during coast, and minimum pulses.
Gains, thresholds, jet mounting and response remain explicit caller data.
Optional mode-contact and shared-tank valve faults are explicit engineering
estimates, not a reconstruction of measured relay or valve transients.
"""
import copy,math
from reference_frames import vector
from saturn_propulsion import positive


class SaturnApsControl:
    def __init__(self,config,modules):
        keys={'attitude_gain','rate_gain_s','on_threshold_rad','off_threshold_rad','minimum_on_s','jets','provenance'}
        if not isinstance(config,dict) or set(config)-{'mode_contacts'}!=keys:raise ValueError('Complete APS control configuration required')
        if 'mode_contacts' in config:
            h=config['mode_contacts']
            if not isinstance(h,dict) or set(h)!={'powered','failed_open','shorted','provenance'} or type(h['powered']) is not bool or not isinstance(h['provenance'],str) or not h['provenance'].strip():raise ValueError('Explicit APS mode-contact supply and fault provenance required')
            for k in ('failed_open','shorted'):
                if not isinstance(h[k],list) or any(type(i) is not int or i not in (0,1) for i in h[k]) or len(set(h[k]))!=len(h[k]):raise ValueError('Unique APS mode-contact fault indices required')
            if set(h['failed_open'])&set(h['shorted']):raise ValueError('Contradictory APS mode-contact faults')
        if not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('APS provenance required')
        if modules is None or any(len(e.get('attitude',[]))!=3 for e in modules.engines):raise ValueError('APS control requires two shared modules with attitude engines')
        self.config=copy.deepcopy(config)
        self.kp=vector(config['attitude_gain'],3,'APS attitude gains');self.kd=vector(config['rate_gain_s'],3,'APS rate gains')
        self.on=positive(config['on_threshold_rad'],'APS on threshold')
        self.off=positive(config['off_threshold_rad'],'APS off threshold',zero=True)
        if self.off>=self.on:raise ValueError('APS off threshold must be below on threshold')
        self.minimum=positive(config['minimum_on_s'],'APS minimum pulse')
        if not isinstance(config['jets'],list) or len(config['jets'])!=2:raise ValueError('Two APS jet mounts required')
        self.jets=[]
        for rows in config['jets']:
            if not isinstance(rows,list) or len(rows)!=3:raise ValueError('Three mounts per APS module required')
            result=[]
            for row in rows:
                if not isinstance(row,dict) or set(row)!={'location_body_m','direction_body','allocation'}:raise ValueError('Complete APS jet geometry and allocation required')
                direction=vector(row['direction_body'],3,'APS jet direction')
                if abs(math.hypot(*direction)-1)>1e-12:raise ValueError('Unit APS jet direction required')
                result.append(dict(location=vector(row['location_body_m'],3,'APS jet location'),direction=direction,allocation=vector(row['allocation'],3,'APS allocation')))
            self.jets.append(result)
        self.until=[[0.]*3 for _ in range(2)];self.mode='disabled';self.seconds=0.
        self.burn_contacts=[False,False];self.contact_events=[]

    def consume_selector(self,event,seconds):
        if not isinstance(event,dict) or any(type(event.get(k)) is not int for k in ('stage_mask','address','cycle')):raise ValueError('Integer APS selector fields required')
        if abs(event['cycle']*168/2048000-seconds)>1e-8:raise ValueError('APS mode contact must use exact selector time')
        # Original GFP timebases 4/5/6/7. The redundant contacts are retained
        # independently; either asserted burn contact inhibits coast pitch/yaw.
        # This OR combination is an explicit engineering relay approximation.
        contact={0o43:(0,True),0o4:(1,True),0o115:(0,False),0o24:(1,False)}.get(event['address']) if event['stage_mask']==0o40000000 else None
        if contact is None:return False
        index,level=contact
        if 'mode_contacts' not in self.config or self.config['mode_contacts']['powered']:self.burn_contacts[index]=level
        self.contact_events.append(dict(seconds=seconds,contact=index,level=level))
        return True

    def actual_contacts(self):
        h=self.config.get('mode_contacts')
        return self.burn_contacts[:] if h is None else [h['powered'] and i not in h['failed_open'] and (level or i in h['shorted']) for i,level in enumerate(self.burn_contacts)]

    def command(self,seconds,errors,rates,propulsion,powered=True):
        if seconds<self.seconds:raise ValueError('Monotone APS time required')
        if type(powered) is not bool:raise ValueError('Explicit APS control supply required')
        errors=vector(errors,3,'APS attitude errors');rates=vector(rates,3,'APS body rates')
        upper=propulsion.stages['SIVB'];enabled=powered and upper['attached'] and not any(propulsion.stages[n]['attached'] for n in ('SIC','SII'))
        burn=any(self.actual_contacts())
        self.mode='disabled' if not enabled else 'burn_roll' if burn else 'coast_three_axis'
        signals=vector([p*e+d*r for p,e,d,r in zip(self.kp,errors,self.kd,rates)],3,'APS control signals')
        if burn:signals[1:]=[0.,0.]
        for i,rows in enumerate(self.jets):
            for j,row in enumerate(rows):
                engine=propulsion.ullage.engines[i]['attitude'][j]
                request=sum(a*b for a,b in zip(row['allocation'],signals))
                if not enabled:engine['command']=False;self.until[i][j]=seconds
                elif engine['command']:
                    if seconds>=self.until[i][j] and request<=self.off:engine['command']=False
                elif request>=self.on:
                    engine['command']=True;engine['starts']+=1;self.until[i][j]=seconds+self.minimum
        self.seconds=seconds

    def snapshot(self):
        return dict(**({'actual_burn_mode_contacts':self.actual_contacts()} if 'mode_contacts' in self.config else {}),mode=self.mode,burn_mode_contacts=self.burn_contacts[:],contact_events=copy.deepcopy(self.contact_events),minimum_pulse_until_s=copy.deepcopy(self.until),configuration=copy.deepcopy(self.config),flight_calibration_verified=False)

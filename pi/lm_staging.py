"""Functional LM EDS staging sequence, AOH section 2.8.3.5.

Two independent, explicitly powered channels. Each modeled healthy channel
fires structural release/deadfacing, waits for K3, then waits for K4 cutting.
Configured delays are not mission calibration. Optional deterministic grouped actuator failures are engineering fault injections.
Optional normalized RC charging/discharging supports supply interruption with
explicit estimated thresholds and retained sequencing. Individual cartridge
physics, analog bus networks and CES internals remain outside this model.
"""
import copy
import math


class LmStaging:
    def __init__(self,config):
        if not isinstance(config,dict) or set(config)-{'power_response'}!={'channels','provenance'}:
            raise ValueError('Explicit staging channels and provenance required')
        if not isinstance(config['provenance'],str) or not config['provenance'].strip():
            raise ValueError('Staging timing provenance required')
        if not isinstance(config['channels'],dict) or set(config['channels'])!={'A','B'}:
            raise ValueError('Both independent EDS channels required')
        self.config=copy.deepcopy(config);self.channels={}
        for name,c in config['channels'].items():
            if not isinstance(c,dict) or set(c)-{'failures'}!={'powered','k3_delay_s','k4_delay_s'} or type(c['powered']) is not bool:
                raise ValueError('Channel power and both relay delays required')
            if 'failures' in c:
                failures=c['failures']
                if not isinstance(failures,dict) or set(failures)!={'structural_release','deadface','cable_cut'} or any(type(v) is not bool for v in failures.values()):
                    raise ValueError('Explicit boolean grouped staging failures required')
            for key in ('k3_delay_s','k4_delay_s'):
                if type(c[key]) not in (int,float) or not math.isfinite(c[key]) or not .015<=c[key]<=.020:
                    raise ValueError('Each source-described relay delay must be 15 to 20 ms')
            self.channels[name]=dict(armed=False,started=None,k3=False,cut=False,cut_attempted=False,structural_release=False,deadface=False)
        self.seconds=0.;self.events=[];self.released=False
        self.response=copy.deepcopy(config.get('power_response'))
        if self.response is not None:
            r=self.response
            if not isinstance(r,dict) or set(r)!={'threshold','discharge_tau_s','provenance'}:raise ValueError('Explicit estimated RC response required')
            if type(r['threshold']) not in (int,float) or not math.isfinite(r['threshold']) or not 0<r['threshold']<1:raise ValueError('RC threshold must be between zero and one')
            if type(r['discharge_tau_s']) not in (int,float) or not math.isfinite(r['discharge_tau_s']) or r['discharge_tau_s']<=0:raise ValueError('Positive finite discharge time required')
            if not isinstance(r['provenance'],str) or not r['provenance'].strip():raise ValueError('Estimated RC provenance required')
            self.power={n:c['powered'] for n,c in config['channels'].items()}
            self.contacts=(False,False,False,False)
            self.deadlines={name:None for name in self.channels}
            for state in self.channels.values():state['charge']=[0.,0.]


    def command(self,master_arm,stage_fire,ces_fire,abort_stage):
        if any(type(x) is not bool for x in (master_arm,stage_fire,ces_fire,abort_stage)):
            raise ValueError('Explicit boolean crew/CES contacts required')
        if self.released:raise ValueError('Staging has already completed')
        # Legacy fixed-delay operation cannot infer interrupted charge state.
        # Require the explicit estimated response before removing power.
        if self.response is None and any(c['started'] is not None for c in self.channels.values()) and not (master_arm or abort_stage):
            raise ValueError('Power removal during EDS firing is not modeled')
        if self.response is not None:self.contacts=(master_arm,stage_fire,ces_fire,abort_stage)
        for name,state in self.channels.items():
            powered=self.power[name] if self.response is not None else self.config['channels'][name]['powered']
            state['armed']=powered and (master_arm or abort_stage)
            if self.response is not None and not state['armed']:self.deadlines[name]=None
            if state['armed'] and (stage_fire or ces_fire) and state['started'] is None:
                state['started']=self.seconds
                failures=self.config['channels'][name].get('failures',{})
                state['structural_release']=not failures.get('structural_release',False)
                state['deadface']=not failures.get('deadface',False)
                self.events.append(dict(seconds=self.seconds,channel=name,event='structural_release_and_deadface',
                                        source='CES' if ces_fire else 'STAGE switch'))
                for action in ('structural_release','deadface'):
                    if failures.get(action,False):self.events.append(dict(seconds=self.seconds,channel=name,event=action+'_failed'))
        # ABORT STAGE arms the buses but initiation still requires the CES
        # contact: do not invent an instantaneous CES fire signal.

    def set_power(self,channel,powered):
        """Apply a supply transition at the current physical boundary."""
        if self.response is None:raise ValueError('Configure estimated RC power response first')
        if channel not in ('A','B') or type(powered) is not bool:raise ValueError('Known channel and boolean supply required')
        if self.released:raise ValueError('Staging has already completed')
        if self.power[channel]==powered:return
        self.power[channel]=powered
        self.events.append(dict(seconds=self.seconds,channel=channel,event='power_restored' if powered else 'power_lost'))
        self.command(*self.contacts)

    def _rc_due(self,name):
        state=self.channels[name]
        if state['started'] is None or state['cut_attempted'] or not state['armed']:
            self.deadlines[name]=None;return None
        if self.deadlines[name] is not None:return self.deadlines[name]
        stage=1 if state['k3'] else 0
        delay=self.config['channels'][name]['k4_delay_s' if stage else 'k3_delay_s']
        threshold=self.response['threshold']
        self.deadlines[name]=self.seconds+max(0.,delay*(1-math.log1p(-state['charge'][stage])/math.log1p(-threshold)))
        return self.deadlines[name]

    def _advance_rc(self,seconds):
        while True:
            due={name:self._rc_due(name) for name in self.channels}
            times=[t for t in due.values() if t is not None]
            boundary=min([seconds]+times);dt=boundary-self.seconds
            for name,state in self.channels.items():
                for i in (0,1):
                    charging=state['armed'] and state['started'] is not None and not state['cut_attempted'] and i==int(state['k3'])
                    delay=self.config['channels'][name]['k4_delay_s' if i else 'k3_delay_s']
                    q=state['charge'][i]
                    state['charge'][i]=q-(1-q)*math.expm1(dt*math.log1p(-self.response['threshold'])/delay) if charging else q*math.exp(-dt/self.response['discharge_tau_s'])
            self.seconds=boundary
            for name,t in due.items():
                if t is None or t>boundary:continue
                state=self.channels[name];self.deadlines[name]=None
                if not state['k3']:
                    state['k3']=True;event='K3'
                else:
                    state['cut_attempted']=True
                    state['cut']=not self.config['channels'][name].get('failures',{}).get('cable_cut',False)
                    event='cable_cut' if state['cut'] else 'cable_cut_failed'
                self.events.append(dict(seconds=boundary,channel=name,event=event))
            if self.seconds>=seconds:break
        self.events.sort(key=lambda e:e['seconds'])
        return any(s['cut'] for s in self.channels.values()) and any(s['structural_release'] for s in self.channels.values())

    @property
    def deadfaced(self):
        # Healthy K6 actuation is represented at the initiation event.
        # No analog contact travel or pyro failure probability is inferred.
        return any(s['deadface'] for s in self.channels.values())

    def next_event(self):
        if self.response is not None:
            times=[self._rc_due(n) for n in self.channels];times=[t for t in times if t is not None]
            return min(times) if times else None
        times=[]
        for name,state in self.channels.items():
            if state['started'] is None or state['cut_attempted']:continue
            c=self.config['channels'][name]
            times.append(state['started']+c['k3_delay_s']+(c['k4_delay_s'] if state['k3'] else 0))
        return min(times) if times else None

    def advance(self,seconds):
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<self.seconds:
            raise ValueError('Monotone finite EDS time required')
        if self.response is not None:return self._advance_rc(seconds)
        for name,state in self.channels.items():
            if state['started'] is None:continue
            c=self.config['channels'][name];k3=state['started']+c['k3_delay_s'];cut=k3+c['k4_delay_s']
            if not state['k3'] and seconds>=k3:
                state['k3']=True;self.events.append(dict(seconds=k3,channel=name,event='K3'))
            if not state['cut_attempted'] and seconds>=cut:
                state['cut_attempted']=True
                state['cut']=not c.get('failures',{}).get('cable_cut',False)
                self.events.append(dict(seconds=cut,channel=name,event='cable_cut' if state['cut'] else 'cable_cut_failed'))
        self.events.sort(key=lambda e:e['seconds'])
        self.seconds=seconds
        return any(s['cut'] for s in self.channels.values()) and any(s['structural_release'] for s in self.channels.values())

    def snapshot(self):
        return dict(**({'supply_power':copy.deepcopy(self.power),'estimated_rc_response':True,'sequencer_memory':'K3 completion and initiated sequence retained across power loss; engineering assumption'} if self.response is not None else {}),seconds=self.seconds,channels=copy.deepcopy(self.channels),events=copy.deepcopy(self.events),
                    released=self.released,deadfaced=self.deadfaced,configuration=copy.deepcopy(self.config),
                    physical_calibration_verified=False,analog_circuits_modeled=False)


def power_schedule(events,duration):
    """Validate all boundary supply transitions before connecting computers."""
    from fractions import Fraction
    if events is None:return {}
    if not isinstance(events,list):raise ValueError('Power event list required')
    result={};previous=-1;seen=set()
    for e in events:
        if not isinstance(e,dict) or set(e)!={'seconds','channel','powered'}:raise ValueError('Timestamped channel supply event required')
        t=e['seconds']
        if type(t) not in (int,float) or not math.isfinite(t) or not 0<=t<duration or (Fraction(str(t))*50).denominator!=1:raise ValueError('Supply event requires an in-run 20 ms boundary')
        if e['channel'] not in ('A','B') or type(e['powered']) is not bool:raise ValueError('Known channel and boolean supply required')
        tick=int(Fraction(str(t))*50);identity=(tick,e['channel'])
        if tick<previous or identity in seen:raise ValueError('Ordered unique supply events required')
        result.setdefault(tick,[]).append(dict(e));seen.add(identity);previous=tick
    return result

"""Explicitly configured DPS pulse-to-force test model; not flight calibration."""
import math

class DescentEngine:
    def __init__(self,c):
        keys={'max_thrust_n','isp_s','fraction_per_pulse','initial_fraction','minimum_fraction','response_s','provenance'}
        if not isinstance(c,dict) or set(c)-{'ignition_delay_s','shutdown_delay_s','on_off_response','counter_ground_at_minimum','isp_curve','erosion_n_s','manual_throttle_fraction'}!=keys:raise ValueError('Complete descent-engine configuration required')
        if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Descent-engine provenance required')
        for k in keys-{'provenance'}:
            if type(c[k]) not in (int,float) or not math.isfinite(c[k]):raise ValueError('Finite engine parameters required')
        if not (0<c['max_thrust_n']<=100000 and 1<=c['isp_s']<=1000 and 0<c['fraction_per_pulse']<=1 and 0<=c['minimum_fraction']<=c['initial_fraction']<=1 and 0<=c['response_s']<=10):raise ValueError('Engine parameters outside test envelope')
        for key in ('ignition_delay_s','shutdown_delay_s'):
            value=c.get(key,0.)
            if type(value) not in (int,float) or not math.isfinite(value) or not 0<=value<=10:raise ValueError('Engine delay must be finite and from zero to ten seconds')
        if c.get('on_off_response','lagged') not in ('lagged','delayed-step'):raise ValueError('Known engine on/off response required')
        if type(c.get('counter_ground_at_minimum',False)) is not bool:raise ValueError('Explicit boolean throttle ground selection required')
        curve=c.get('isp_curve')
        if curve is not None:
            if not isinstance(curve,list) or len(curve)<2 or any(not isinstance(row,list) or len(row)!=2 or any(type(v) not in (int,float) or not math.isfinite(v) or v<=0 for v in row) or not 1<=row[1]<=1000 for row in curve):raise ValueError('Ordered positive thrust/ISP calibration points required')
            if any(a[0]>=b[0] for a,b in zip(curve,curve[1:])):raise ValueError('Increasing thrust points required')
            if curve[0][0]>c['minimum_fraction']*c['max_thrust_n'] or curve[-1][0]<c['max_thrust_n']:raise ValueError('ISP table must cover commanded thrust range')
            if c.get('on_off_response')!='delayed-step':raise ValueError('Tabulated ISP requires delayed-step on/off response')
        erosion=c.get('erosion_n_s',0.)
        if type(erosion) not in (int,float) or not math.isfinite(erosion) or not 0<=erosion<=100:raise ValueError('Finite nonnegative erosion rate required')
        if 'manual_throttle_fraction' in c:
            value=c['manual_throttle_fraction']
            if type(value) not in (int,float) or not math.isfinite(value) or not c['minimum_fraction']<=value<=1:raise ValueError('Explicit manual DPS fraction within throttle range required')
        self.manual_active=False;self.applied_fraction=c['initial_fraction']
        self.erosion_n=0.
        self.seconds=0.;self.requested_enabled=False;self.valve_enabled=False;self.pending_transition=None
        self.config=dict(c);self.command=c['initial_fraction'];self.level=0.;self.baseline=None;self.force=0.;self.burned=0.;self.pulses=0
    def step(self,dt,state,enabled,fuel):
        if type(dt) not in (float,int) or not math.isfinite(dt) or not 0<dt<=.020000001 or type(enabled) is not bool or type(fuel) not in (float,int) or not math.isfinite(fuel) or fuel<0:raise ValueError('Invalid engine step')
        t=state.get('throttle') if isinstance(state,dict) else None
        if not isinstance(t,dict) or any(type(t.get(k)) is not int or t[k]<0 for k in ('positive','negative','zero')):raise ValueError('Throttle cumulative pulse telemetry required')
        current=tuple(t[k] for k in ('positive','negative','zero'))
        if self.baseline is not None and any(a<b for a,b in zip(current,self.baseline)):raise ValueError('Throttle counter reset: reattach the vehicle before continuing')
        # Cumulative telemetry has no ordering. Do not guess at saturation when
        # commands reverse between sampled vehicle boundaries.
        if self.baseline is not None and current[0]>self.baseline[0] and current[1]>self.baseline[1]:raise ValueError('Mixed throttle directions: use a shorter synchronized boundary')
        delta=0 if self.baseline is None else (current[0]-self.baseline[0])-(current[1]-self.baseline[1])
        ground=self.config['minimum_fraction'] if self.config.get('counter_ground_at_minimum') else 0.
        command=max(ground,min(1.,self.command+delta*self.config['fraction_per_pulse']))
        if self.config.get('counter_ground_at_minimum'):
            if type(state.get('channel30')) is not int or not 0<=state['channel30']<=0o77777:raise ValueError('Engine arm contact required for grounded throttle counter')
            if state['channel30']&4:command=ground
        automatic_command=command;manual=False
        if 'manual_throttle_fraction' in self.config:
            if type(state.get('channel30')) is not int or not 0<=state['channel30']<=0o77777:raise ValueError('Fresh DPS throttle-mode contact required')
            manual=bool(state['channel30']&0o20)
            if manual:command=self.config['manual_throttle_fraction']
        if enabled!=self.requested_enabled:
            self.requested_enabled=enabled
            delay=self.config.get('ignition_delay_s' if enabled else 'shutdown_delay_s',0.)
            # A command reversed before its response time cancels the pending
            # transition; it cannot leave a late ignition after cutoff.
            self.pending_transition=(self.seconds+delay,enabled) if enabled!=self.valve_enabled else None
        end_time=self.seconds+dt
        segments=[]
        if self.pending_transition and self.pending_transition[0]<=end_time:
            at,value=self.pending_transition
            segments.append((max(0.,at-self.seconds),self.valve_enabled,False))
            self.valve_enabled=value;self.pending_transition=None
            segments.append((max(0.,end_time-at),self.valve_enabled,True))
        else:segments=[(dt,self.valve_enabled,False)]
        tau=self.config['response_s'];level=self.level;integral=0.;target=0.;consumed=0.
        maximum=self.config['max_thrust_n'];erosion=self.erosion_n
        for duration,valve,transition in segments:
            full=valve and fuel>0 and command>=1.
            target=(max(self.config['minimum_fraction'],command)+(erosion/maximum if full else 0.)) if valve and fuel>0 else 0.
            ramp=self.config.get('erosion_n_s',0.)/maximum if full else 0.
            if transition and self.config.get('on_off_response')=='delayed-step':level=target
            initial=level
            def response(t):
                return target+ramp*(t-tau)+(initial-target+ramp*tau)*math.exp(-t/tau) if tau else target+ramp*t
            decay=math.exp(-duration/tau) if tau else 0.
            area=(target*duration+ramp*(duration*duration/2-tau*duration)+(initial-target+ramp*tau)*tau*(1-decay)) if tau else target*duration+ramp*duration*duration/2
            integral+=max(0.,area)
            if self.config.get('isp_curve') is None:
                consumed+=max(0.,area)*maximum/(self.config['isp_s']*9.80665)
            elif duration and valve and fuel>0:
                # Three-point Gauss quadrature of instantaneous mass flow. Output
                # edges already split valve transitions; refinement tests bound
                # interpolation-knot error without inventing an ISP extrapolation.
                for node,weight in ((-math.sqrt(3/5),5/9),(0.,8/9),(math.sqrt(3/5),5/9)):
                    force=max(0.,response(duration*(node+1)/2)*maximum)
                    consumed+=duration/2*weight*force/(self._isp(force)*9.80665)
            level=response(duration);erosion+=ramp*maximum*duration
        self.seconds=end_time;self.erosion_n=erosion
        if target==0 and level<1e-12:level=0.
        requested=max(0.,integral*maximum)
        burned=min(consumed,fuel)
        impulse=requested*(burned/consumed if consumed else 0.)
        if burned>=fuel:level=0.
        self.manual_active=manual;self.applied_fraction=command
        self.baseline=current;self.command=automatic_command;self.level=level;self.force=impulse/dt;self.burned+=burned;self.pulses+=delta
        return self.force,burned
    def _isp(self,force):
        curve=self.config['isp_curve']
        if force<curve[0][0]-1e-6 or force>curve[-1][0]+1e-6:
            raise ValueError('DPS thrust outside calibrated ISP table; extrapolation prohibited')
        force=max(curve[0][0],min(curve[-1][0],force))
        for (x,a),(y,b) in zip(curve,curve[1:]):
            if force<=y:return a+(b-a)*(force-x)/(y-x)
        return curve[-1][1]
    def snapshot(self):
        return dict(**({'manual_throttle_active':self.manual_active,'applied_command_fraction':self.applied_fraction} if 'manual_throttle_fraction' in self.config else {}),erosion_n=self.erosion_n,isp_model='tabulated' if self.config.get('isp_curve') else 'constant',requested_enabled=self.requested_enabled,valve_enabled=self.valve_enabled,pending_transition=list(self.pending_transition) if self.pending_transition else None,command_fraction=self.command,response_fraction=self.level,average_thrust_n=self.force,burned_kg=self.burned,net_pulses_since_attach=self.pulses,pulse_baseline=list(self.baseline) if self.baseline is not None else None,flight_calibration_verified=False,provenance=self.config['provenance'])

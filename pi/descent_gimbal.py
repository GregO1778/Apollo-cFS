"""Source-mapped LM trim commands with explicit, uncalibrated test geometry."""
import math
from rigid_body import cross
from reference_frames import vector

class DescentGimbal:
    def __init__(self,c):
        keys={'enabled','rate_rad_s','limit_rad','initial_angles_rad','pitch_axis_body','roll_axis_body','provenance'}
        if not isinstance(c,dict) or not keys<=set(c) or set(c)-keys-{'nominal_direction_body','response_delay_s','full_thrust_flex_rad','thrust_reference_n'}:raise ValueError('Complete descent-gimbal configuration required')
        if type(c['enabled']) is not bool or not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Gimbal enable and provenance required')
        for k in ('rate_rad_s','limit_rad'):
            if type(c[k]) not in (int,float) or not math.isfinite(c[k]) or not 0<c[k]<=.5:raise ValueError('Positive finite gimbal rate/limit within bench envelope required')
        delay=c.get('response_delay_s',0.)
        if type(delay) not in (int,float) or not math.isfinite(delay) or not 0<=delay<=1:raise ValueError('Finite gimbal response delay from zero to one second required')
        self.flex=vector(c.get('full_thrust_flex_rad',[0.,0.]),2,'Full-thrust mount flex')
        if any(abs(a)>.05 for a in self.flex):raise ValueError('Mount flex outside small-angle model envelope')
        if ('full_thrust_flex_rad' in c)!=('thrust_reference_n' in c):raise ValueError('Mount flex requires its reference thrust')
        reference=c.get('thrust_reference_n',1.)
        if type(reference) not in (int,float) or not math.isfinite(reference) or not 0<reference<=100000:raise ValueError('Positive finite flex reference thrust required')
        self.thrust_fraction=0.;self.mid_angles=None
        self.seconds=0.;self.pending=[];self.drive=[0,0];self.delay=delay
        self.nominal=vector(c.get('nominal_direction_body',[0.,0.,1.]),3,'Nominal thrust direction')
        if abs(math.hypot(*self.nominal)-1)>1e-10:raise ValueError('Unit nominal thrust direction required')
        self.axes=[vector(c[k],3,k) for k in ('pitch_axis_body','roll_axis_body')]
        if any(abs(math.hypot(*a)-1)>1e-10 or abs(sum(x*y for x,y in zip(a,self.nominal)))>1e-10 for a in self.axes) or abs(sum(a*b for a,b in zip(*self.axes)))>1e-10:raise ValueError('Orthogonal unit gimbal axes perpendicular to nominal thrust required')
        self.angles=vector(c['initial_angles_rad'],2,'Initial pitch/roll angles')
        if any(abs(a)>c['limit_rad'] for a in self.angles):raise ValueError('Initial gimbal angle exceeds stop')
        self.config=dict(c);self.commands=[0,0];self.inhibited=True;self.at_stop=[False,False]
        self.mid_direction=self.direction(self.angles)
    def direction(self,angles,thrust_fraction=None):
        v=self.nominal[:]
        # Explicit test convention: pitch then roll about supplied body-fixed axes.
        for axis,angle in zip(self.axes,[a+(self.thrust_fraction if thrust_fraction is None else thrust_fraction)*f for a,f in zip(angles,self.flex)]):
            co=math.cos(angle);si=math.sin(angle);dot=sum(a*b for a,b in zip(axis,v));perp=cross(axis,v)
            v=[v[i]*co+perp[i]*si+axis[i]*dot*(1-co) for i in range(3)]
        return v
    def apply_thrust(self,force_n):
        if type(force_n) not in (int,float) or not math.isfinite(force_n) or force_n<0:raise ValueError('Nonnegative finite thrust required for mount flex')
        fraction=force_n/self.config.get('thrust_reference_n',1.) if any(self.flex) else 0.
        if fraction>1+1e-9:raise ValueError('Thrust exceeds calibrated mount-flex reference')
        self.thrust_fraction=min(1.,fraction)
        self.mid_direction=self.direction(self.mid_angles if self.mid_angles is not None else self.angles)
        return self.mid_direction[:]
    def step(self,dt,state):
        if type(dt) not in (int,float) or not math.isfinite(dt) or not 0<dt<=.020000001:raise ValueError('Gimbal interval must be at most 20 ms')
        if not isinstance(state,dict) or any(type(state.get(k)) is not int or not 0<=state[k]<=0o77777 for k in ('channel12','channel30','channel32')):raise ValueError('LM gimbal output and crew contact telemetry required')
        bits=state['channel12'];commands=[]
        for neg,pos in ((1<<8,1<<9),(1<<10,1<<11)):
            if bits&neg and bits&pos:raise ValueError('Conflicting gimbal directions in channel 12')
            commands.append(int(bool(bits&pos))-int(bool(bits&neg)))
        inhibited=not self.config['enabled'] or bool(state['channel30']&0o1000) or not bool(state['channel32']&0o400)
        end_time=self.seconds+dt
        if inhibited:
            self.pending=[];self.drive=[0,0]
        elif self.inhibited or commands!=self.commands:
            self.pending.append((self.seconds+self.delay,commands[:]))
        # Motor command changes take effect at their delayed physical edge.
        # Integrate both halves separately to retain the midpoint force direction.
        def integrate(until):
            cursor=self.seconds
            while self.pending and self.pending[0][0]<=until+1e-12:
                at,drive=self.pending.pop(0)
                self._move(max(0.,at-cursor));cursor=max(cursor,at);self.drive=drive
            self._move(max(0.,until-cursor));self.seconds=until
        integrate(self.seconds+dt/2)
        self.mid_angles=self.angles[:]
        self.mid_direction=self.direction(self.angles)
        integrate(end_time)
        self.commands=commands;self.inhibited=inhibited
        end=self.angles;limit=self.config['limit_rad']
        self.at_stop=[abs(a)>=limit for a in end]
        return self.mid_direction[:]
    def _move(self,dt):
        limit=self.config['limit_rad']
        self.angles=[max(-limit,min(limit,a+v*self.config['rate_rad_s']*dt)) for a,v in zip(self.angles,self.drive)]
    def snapshot(self):
        return dict(mount_flex_rad=[self.thrust_fraction*x for x in self.flex],angles_rad=self.angles[:],commands=self.commands[:],effective_commands=self.drive[:],response_delay_s=self.delay,inhibited=self.inhibited,at_stop=self.at_stop[:],
                    thrust_direction_body=self.direction(self.angles),midpoint_thrust_direction_body=self.mid_direction[:],
                    flight_calibration_verified=False,provenance=self.config['provenance'])

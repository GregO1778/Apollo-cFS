"""Continuous Saturn FCC signal paths with explicit mission configuration.

The architecture follows NASA 20200002830 section 2.2: independent attitude
and rate filters and gains. No AS-512 coefficients or relay addresses are
inferred. This module does not model triplex voting, APS phase-plane control,
structural modes, rate-gyro electronics or hydraulic servovalve mechanics.
"""
import copy
import math
from reference_frames import vector


def scalar(value,label):
    if type(value) not in (int,float) or not math.isfinite(value):raise ValueError('Finite '+label+' required')
    return float(value)


def duration(value):
    value=scalar(value,'slice')
    if not 0<value<=.020000001:raise ValueError('Control slice must be positive and at most 20 ms')
    return value


class AnalogFilter:
    """Cascade of stable proper second-order sections, coefficients descending.

    A section has numerator [b2,b1,b0] and denominator [1,a1,a0]. All
    section states are integrated together; intermediate outputs are evaluated
    at each RK stage. Empty sections explicitly mean unity, not missing data.
    """
    def __init__(self,sections):
        if not isinstance(sections,list) or len(sections)>4:raise ValueError('Zero to four explicit filter sections required')
        self.sections=copy.deepcopy(sections);self.state=[0.]*(2*len(sections));self.rate=0.
        for section in self.sections:
            if not isinstance(section,dict) or set(section)!={'numerator','denominator'}:raise ValueError('Filter numerator and denominator required')
            b=vector(section['numerator'],3,'Numerator');a=vector(section['denominator'],3,'Denominator')
            if a[0]!=1 or a[1]<=0 or a[2]<=0:raise ValueError('Normalized strictly stable second-order denominator required')
            section.update(numerator=b,denominator=a)
            self.rate=max(self.rate,a[1]+math.sqrt(a[2]))
        if self.rate>5000:raise ValueError('Filter poles exceed supported temporal resolution')

    def evaluate(self,state,value):
        derivative=[]
        for index,section in enumerate(self.sections):
            x,v=state[2*index:2*index+2];_,a1,a0=section['denominator'];b2,b1,b0=section['numerator']
            derivative.extend((v,value-a1*v-a0*x))
            value=b2*value+(b1-a1*b2)*v+(b0-a0*b2)*x
        return derivative,value

    def step(self,dt,value):
        dt=duration(dt);value=scalar(value,'filter input');state=self.state[:]
        steps=max(1,math.ceil(dt*self.rate/.05));h=dt/steps
        for _ in range(steps):
            a,_=self.evaluate(state,value)
            b,_=self.evaluate([x+h*y/2 for x,y in zip(state,a)],value)
            c,_=self.evaluate([x+h*y/2 for x,y in zip(state,b)],value)
            d,_=self.evaluate([x+h*y for x,y in zip(state,c)],value)
            state=[x+h*(a[i]+2*b[i]+2*c[i]+d[i])/6 for i,x in enumerate(state)]
        _,output=self.evaluate(state,value)
        if not all(math.isfinite(x) for x in [*state,output]):raise ValueError('Filter overflow')
        self.state=state
        return output


class FlightControlComputer:
    """Three-axis filtered PD paths selected by explicit relay-bank identity.

    Signed gains include the caller's documented error/rate polarity. Bank
    changes preserve that bank's prior stored state or reset it, as explicitly
    requested; hardware relay/transient equivalence is not inferred.
    """
    axes=('roll','pitch','yaw')
    def __init__(self,configuration):
        if not isinstance(configuration,dict) or set(configuration)!={'banks','initial_bank','state_on_select','provenance'}:raise ValueError('Complete FCC configuration required')
        if not isinstance(configuration['provenance'],str) or not configuration['provenance'].strip():raise ValueError('FCC parameter provenance required')
        if configuration['state_on_select'] not in ('reset','retain'):raise ValueError('Explicit relay state policy required')
        banks=configuration['banks']
        if not isinstance(banks,dict) or not banks or any(not isinstance(k,str) or not k for k in banks):raise ValueError('Named FCC banks required')
        self.configuration=copy.deepcopy(configuration);self.banks={};self.seconds=0.;self.switches=[];self.output=[0.,0.,0.]
        for name,axes in banks.items():
            if not isinstance(axes,dict) or set(axes)!=set(self.axes):raise ValueError('All three FCC axes required')
            self.banks[name]={}
            for axis,c in axes.items():
                if not isinstance(c,dict) or set(c)!={'attitude_gain','rate_gain_s','attitude_sections','rate_sections'}:raise ValueError('Complete axis gains and filters required')
                self.banks[name][axis]=dict(attitude_gain=scalar(c['attitude_gain'],'attitude gain'),rate_gain_s=scalar(c['rate_gain_s'],'rate gain'),
                    attitude=AnalogFilter(c['attitude_sections']),rate=AnalogFilter(c['rate_sections']))
        self.bank=configuration['initial_bank']
        if self.bank not in self.banks:raise ValueError('Unknown initial FCC bank')

    def select(self,bank):
        if bank not in self.banks:raise ValueError('Unknown FCC relay bank')
        if bank==self.bank:return
        if self.configuration['state_on_select']=='reset':
            for c in self.banks[bank].values():
                for path in ('attitude','rate'):c[path].state=[0.]*len(c[path].state)
        self.bank=bank;self.switches.append(dict(seconds=self.seconds,bank=bank))

    def step(self,dt,attitude_error_rad,measured_rate_rad_s,powered=True):
        dt=duration(dt);errors=vector(attitude_error_rad,3,'Attitude errors');rates=vector(measured_rate_rad_s,3,'Measured rates')
        if type(powered) is not bool:raise ValueError('Explicit FCC power state required')
        if not powered:errors=[0.,0.,0.];rates=[0.,0.,0.]
        candidate=copy.deepcopy(self.banks[self.bank]);outputs=[]
        for index,axis in enumerate(self.axes):
            c=candidate[axis]
            outputs.append(c['attitude_gain']*c['attitude'].step(dt,errors[index])+c['rate_gain_s']*c['rate'].step(dt,rates[index]))
        if not powered:outputs=[0.,0.,0.]
        vector(outputs,3,'FCC output')
        self.banks[self.bank]=candidate;self.seconds+=dt;self.output=outputs
        return outputs[:]

    def snapshot(self):
        return dict(seconds=self.seconds,bank=self.bank,output_rad=self.output[:],switches=copy.deepcopy(self.switches),
                    filter_states={name:{axis:{p:c[p].state[:] for p in ('attitude','rate')} for axis,c in axes.items()} for name,axes in self.banks.items()},
                    configuration=copy.deepcopy(self.configuration),as512_calibration_verified=False,
                    model='continuous filtered attitude/rate paths; explicit signed gains and relay state policy')


class RateLimitedActuator:
    """Explicit first-order lag with slew limit and angle stops.

    Integrates saturated linear motion followed by exponential motion exactly
    for a constant command. This is a component model, not a claim to reproduce
    the Saturn hydraulic actuator transfer function.
    """
    def __init__(self,configuration):
        if not isinstance(configuration,dict) or set(configuration)-{'hardware'}!={'time_constant_s','rate_limit_rad_s','angle_limit_rad','initial_rad','provenance'}:raise ValueError('Complete actuator configuration required')
        self.configuration=copy.deepcopy(configuration)
        hardware=configuration.get('hardware',dict(powered=True,failed=False))
        if not isinstance(hardware,dict) or set(hardware)!={'powered','failed'} or any(type(x) is not bool for x in hardware.values()):raise ValueError('Explicit servo supply and failure state required')
        self.hardware=copy.deepcopy(hardware)
        self.tau=scalar(configuration['time_constant_s'],'actuator time constant');self.rate=scalar(configuration['rate_limit_rad_s'],'actuator rate limit')
        self.limit=scalar(configuration['angle_limit_rad'],'actuator travel limit');self.angle=scalar(configuration['initial_rad'],'initial actuator angle')
        if min(self.tau,self.rate,self.limit)<=0 or self.limit>=math.pi/2 or abs(self.angle)>self.limit:raise ValueError('Invalid actuator envelope')
        if not isinstance(configuration['provenance'],str) or not configuration['provenance'].strip():raise ValueError('Actuator provenance required')

    def step(self,dt,command):
        dt=duration(dt);command=scalar(command,'actuator command');target=max(-self.limit,min(self.limit,command))
        if not self.hardware['powered'] or self.hardware['failed']:return self.angle
        error=target-self.angle;magnitude=abs(error);sign=math.copysign(1.,error)
        linear=min(dt,max(0.,magnitude/self.rate-self.tau))
        angle=self.angle+sign*self.rate*linear
        angle+=(target-angle)*(-math.expm1(-(dt-linear)/self.tau))
        if not math.isfinite(angle):raise ValueError('Actuator overflow')
        self.angle=max(-self.limit,min(self.limit,angle));return self.angle

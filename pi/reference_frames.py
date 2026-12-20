"""Scalar-first Hamilton quaternions mapping local vectors to parent axes."""
import math

def vector(value,size,label):
    if not isinstance(value,(list,tuple)) or len(value)!=size or any(type(x) not in (int,float) or not math.isfinite(x) for x in value):
        raise ValueError(label+' requires '+str(size)+' finite numbers')
    return [float(x) for x in value]

def quaternion(value):
    q=vector(value,4,'Quaternion');norm=math.sqrt(sum(x*x for x in q))
    if abs(norm-1)>1e-6:raise ValueError('Quaternion must have unit length')
    return [x/norm for x in q]

def multiply(a,b):
    w,x,y,z=a;v,i,j,k=b
    return [w*v-x*i-y*j-z*k,w*i+x*v+y*k-z*j,w*j-x*k+y*v+z*i,w*k+x*j-y*i+z*v]

def inverse(q):return [q[0],-q[1],-q[2],-q[3]]

def rotate(q,v):return multiply(multiply(q,[0,*v]),inverse(q))[1:]

def advance(q,body_rate,dt):
    speed=math.sqrt(sum(x*x for x in body_rate))
    if speed==0:return q[:]
    half=speed*dt/2;s=math.sin(half)/speed
    out=multiply(q,[math.cos(half),*[s*x for x in body_rate]])
    norm=math.sqrt(sum(x*x for x in out))
    return [x/norm for x in out]


def gimbal_angles(body_to_inertial, stable_to_inertial, *, middle_limit_rad=math.pi/3):
    """Return outer X, inner Y, middle Z radians for Ry(Y) Rz(Z) Rx(X).

    Convention matches pinned VirtualAGC LM_Simulator AGC_IMU.tcl's
    body-to-stable-member velocity transformation. No flight alignment implied.
    """
    if type(middle_limit_rad) not in (int,float) or not math.isfinite(middle_limit_rad) or not 0<middle_limit_rad<math.pi/2:
        raise ValueError('Gimbal envelope must stay strictly below the coordinate singularity')
    q=multiply(inverse(quaternion(stable_to_inertial)),quaternion(body_to_inertial))
    columns=[rotate(q,v) for v in ([1,0,0],[0,1,0],[0,0,1])]
    middle=math.asin(max(-1.,min(1.,columns[0][1])))
    if abs(middle)>middle_limit_rad:raise ValueError('Middle gimbal exceeds configured sensor envelope')
    return [math.atan2(-columns[2][1],columns[1][1]),
            math.atan2(-columns[0][2],columns[0][0]),middle]


class AttitudeCduLink:
    """Conservative 50 Hz shared pulse source with counter-consistency checks."""
    quantum=2*math.pi/32768
    def __init__(self, maximum_pulses_per_slice=1):
        if type(maximum_pulses_per_slice) is not int or not 1<=maximum_pulses_per_slice<=64:
            raise ValueError('CDU slice limit must be from 1 to 64; batches require fast CDU delivery')
        self.maximum_pulses_per_slice=maximum_pulses_per_slice
        self.counts=[0,0,0];self.pulses=[0,0,0];self.resets=0
        self.angles=[0.,0.,0.];self.inhibited=False
        self.reacquiring=False;self.recovery_started=None;self.last_seconds=None
        self.recoveries=0;self.last_recovery_seconds=None
    def reset(self):
        self.counts=[0,0,0];self.resets+=1
        self.reacquiring=True;self.recovery_started=None
    def plan(self,body,stable,lm,ags,seconds=None):
        if seconds is not None:
            if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<0 or (self.last_seconds is not None and seconds<self.last_seconds):
                raise ValueError('Monotonic finite simulation time required for CDU recovery')
            self.last_seconds=seconds
        elif self.reacquiring:raise ValueError('Simulation time required for CDU recovery')
        angles=gimbal_angles(body,stable)
        inhibited=bool(lm['channel12']&0o20)
        self.angles=angles;self.inhibited=inhibited
        if inhibited:return [0,0,0]
        if lm['cdu']!=[n%32768 for n in self.counts] or ags['angle_inputs']!=[
                (self.counts[i]*4)&0o377774 for i in (1,0,2)]:
            raise ValueError('Attitude CDU counters diverged; restart and establish the bench reference')
        if self.reacquiring:
            if self.recovery_started is None:self.recovery_started=seconds
            if seconds-self.recovery_started>20+1e-9:
                raise ValueError('CDU reacquisition exceeded the 20 second bench deadline')
        changes=[]
        for angle,count in zip(angles,self.counts):
            # Nearest equivalent angle prevents a full-turn burst across +/-pi.
            delta=(angle/self.quantum-count+16384)%32768-16384
            change=math.trunc(delta+math.copysign(1e-9,delta))
            if abs(change)>self.maximum_pulses_per_slice:
                if self.reacquiring:change=self.maximum_pulses_per_slice if change>0 else -self.maximum_pulses_per_slice
                else:raise ValueError('Attitude CDU source exceeds one pulse per 20 ms' if self.maximum_pulses_per_slice==1 else 'Attitude CDU source exceeds configured fast-pulse slice limit')
            changes.append(change)
        # Counters were checked above after the preceding engine slice drained.
        # Do not claim recovery merely because the last pulse was queued.
        if self.reacquiring and not any(changes):
            self.reacquiring=False;self.recoveries+=1
            self.last_recovery_seconds=seconds-self.recovery_started
        return changes
    def commit(self,changes):
        for i,count in enumerate(changes):self.counts[i]+=count;self.pulses[i]+=abs(count)
    def snapshot(self):
        return dict(mode='orientation-derived bench pulses',gimbal_angles_rad=self.angles[:],
                    delivered_counts=self.counts[:],absolute_pulses=self.pulses[:],
                    zero_resets=self.resets,inhibited=self.inhibited,
                    reacquiring=self.reacquiring,functional_recoveries=self.recoveries,
                    last_recovery_seconds=self.last_recovery_seconds,
                    recovery_deadline_seconds=20,
                    maximum_pulses_per_axis_per_second=50*self.maximum_pulses_per_slice,flight_alignment_validated=False,
                    post_zero_reacquisition_validated=False)

class AccelerometerCalibration:
    """Sensor output = (1 + scale_error) * mounted specific force + bias."""
    def __init__(self,config):
        if not isinstance(config,dict) or set(config)-{'sensor_to_parent','bias_m_s2','scale_error'}:raise ValueError('Invalid accelerometer calibration')
        self.mount=quaternion(config.get('sensor_to_parent',[1,0,0,0]))
        self.bias=vector(config.get('bias_m_s2',[0,0,0]),3,'Bias')
        self.scale=vector(config.get('scale_error',[0,0,0]),3,'Scale error')
        if any(abs(x)>.1 for x in self.scale) or any(abs(x)>1 for x in self.bias):raise ValueError('Calibration outside bench range')
    def measure(self,force):
        mounted=rotate(inverse(self.mount),force)
        return [(1+self.scale[i])*mounted[i]+self.bias[i] for i in range(3)]
    def measure_delta_velocity(self,delta):
        mounted=rotate(inverse(self.mount),delta)
        return [(1+self.scale[i])*mounted[i] for i in range(3)]

class GyroscopeCalibration:
    """Mounted body rates with explicitly supplied bias and scale error."""
    def __init__(self, config):
        if not isinstance(config,dict) or set(config)-{'sensor_to_parent','bias_rad_s','scale_error'}:
            raise ValueError('Invalid gyroscope calibration')
        self.mount=quaternion(config.get('sensor_to_parent',[1,0,0,0]))
        self.bias=vector(config.get('bias_rad_s',[0,0,0]),3,'Gyro bias')
        self.scale=vector(config.get('scale_error',[0,0,0]),3,'Gyro scale error')
        if any(abs(x)>.1 for x in self.scale) or any(abs(x)>.01 for x in self.bias):
            raise ValueError('Gyroscope calibration outside supported range')
    def measure(self, body_rate):
        mounted=rotate(inverse(self.mount),vector(body_rate,3,'Body rate'))
        return [(1+self.scale[i])*mounted[i]+self.bias[i] for i in range(3)]

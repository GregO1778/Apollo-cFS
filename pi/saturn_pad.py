"""Explicit rotating rigid pad restraint and displacement-based breakwire.

No arm compliance, load limits, contact after release or AS-512 calibration.
"""
import math
from reference_frames import vector,rotate,inverse,multiply
from rigid_body import cross


class SaturnPad:
    def __init__(self,config,position,velocity,attitude,rate,center):
        keys={'angular_velocity_inertial_rad_s','ignition_seconds','release_seconds','liftoff_distance_m','provenance'}
        if not isinstance(config,dict) or set(config)!=keys:raise ValueError('Complete pad configuration required')
        if not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('Pad provenance required')
        self.omega=vector(config['angular_velocity_inertial_rad_s'],3,'Pad angular velocity')
        for k in ('ignition_seconds','release_seconds','liftoff_distance_m'):
            v=config[k]
            if type(v) not in (int,float) or not math.isfinite(v) or v<0:raise ValueError('Invalid pad '+k)
        self.ignition=config['ignition_seconds'];self.release=config['release_seconds'];self.distance=config['liftoff_distance_m']
        if self.release<=self.ignition or self.distance<=0:raise ValueError('Pad release must follow ignition and breakwire distance must be positive')
        for actual,expected in ((velocity,cross(self.omega,position)),(rate,rotate(inverse(attitude),self.omega))):
            if any(abs(a-b)>1e-7 for a,b in zip(actual,expected)):raise ValueError('Initial vehicle motion must match rotating pad')
        self.datum=[a-b for a,b in zip(position,rotate(attitude,center))]
        self.attitude=attitude[:];self.liftoff=False;self.liftoff_seconds=None
        self.force=[0.,0.,0.];self.torque=[0.,0.,0.]

    def state(self,seconds,center):
        speed=math.hypot(*self.omega)
        q=[1.,0,0,0] if not speed else [math.cos(speed*seconds/2),*[math.sin(speed*seconds/2)*x/speed for x in self.omega]]
        attitude=multiply(q,self.attitude)
        datum=rotate(q,self.datum)
        position=[a+b for a,b in zip(datum,rotate(attitude,center))]
        return position,cross(self.omega,position),attitude,rotate(inverse(attitude),self.omega)

    def observe(self,seconds,position,attitude,center):
        if seconds<self.release or self.liftoff:return
        held,_,q,_=self.state(seconds,center)
        # Compare structural datums, so tank burn and COM movement cannot
        # manufacture a breakwire displacement.
        actual=[a-b for a,b in zip(position,rotate(attitude,center))]
        expected=[a-b for a,b in zip(held,rotate(q,center))]
        axis=rotate(q,[1.,0,0])
        if sum((a-b)*n for a,b,n in zip(actual,expected,axis))>=self.distance:
            self.liftoff=True;self.liftoff_seconds=seconds

    def snapshot(self,seconds):
        return dict(held=seconds<self.release,ignition_seconds=self.ignition,release_seconds=self.release,
                    liftoff=self.liftoff,liftoff_seconds=self.liftoff_seconds,
                    reaction_force_body_n=self.force[:],reaction_torque_body_nm=self.torque[:],
                    flight_calibration_verified=False)

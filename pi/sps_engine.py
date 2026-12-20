"""Configured SPS fixed-axis propulsion driven by Artemis channel 11 bit 13.

P40-P47 SPSON sets bit 13; ENGOFF clears it. Bit 14 is S-IVB cutoff,
not SPS engine-off. Tank/response/mount data are supplied explicitly. TVC,
pressure/feed circuits and CM/SM separation are outside this component.
"""
import copy,math
from reference_frames import vector,quaternion,rotate
from rigid_body import cross,physical_inertia
from sps_tvc import SpsTvc
from saturn_stage_control import engine_wrench

class SpsEngine:
    def __init__(self,config):
        scalars={'fuel_kg','oxidizer_kg','mixture_ratio','thrust_n','isp_s','rise_s','fall_s'}
        keys=scalars|{'engine_to_body','location_body_m','inertia_per_kg_m2','armed','provenance'}
        if not isinstance(config,dict) or set(config)-{'tvc','gimbal_bias_rad','gimbal_order'}!=keys:raise ValueError('Complete SPS configuration required')
        for k in scalars:
            v=config[k]
            if type(v) not in (int,float) or not math.isfinite(v) or v<=0:raise ValueError('Positive finite SPS parameter required: '+k)
        if type(config['armed']) is not bool or not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('Explicit SPS arm and provenance required')
        physical_inertia(config['inertia_per_kg_m2'],allow_zero=True)
        self.tvc=SpsTvc(config['tvc']) if 'tvc' in config else None
        self.config=copy.deepcopy(config);self.location=vector(config['location_body_m'],3,'SPS location')
        self.bias=vector(config.get('gimbal_bias_rad',[0.,0.]),2,'SPS mechanical gimbal bias')
        if max(abs(x) for x in self.bias)>=math.pi/2:raise ValueError('SPS mechanical bias outside gimbal envelope')
        self.gimbal_order=config.get('gimbal_order','RzRy')
        if self.gimbal_order not in ('RzRy','RyRz'):raise ValueError('Unsupported SPS gimbal order')
        self.direction=self.wrench(*self.bias,1.)[0]
        self.fuel=config['fuel_kg'];self.oxidizer=config['oxidizer_kg'];self.fraction=0.;self.seconds=0.;self.impulse=0.;self.burned=0.;self.command=False
        flow=config['thrust_n']/(config['isp_s']*9.80665)
        if not math.isfinite(flow) or flow<=0:raise ValueError('SPS mass flow outside finite range')
        self.flow=flow
    def wrench(self,pitch,yaw,thrust):
        if self.gimbal_order=='RzRy':return engine_wrench(self.location,self.config['engine_to_body'],pitch,yaw,thrust)
        # Artemis S40.2,3 SCAXIS is the engine-axis column, not XSCREF.
        # Ry(pitch) Rz(yaw) [T,0,0], including mechanical biases.
        force=rotate(quaternion(self.config['engine_to_body']),[thrust*math.cos(pitch)*math.cos(yaw),thrust*math.sin(yaw),-thrust*math.sin(pitch)*math.cos(yaw)])
        return force,cross(self.location,force)
    @property
    def mass(self):return self.fuel+self.oxidizer
    def step(self,dt,channel11,enabled):
        if type(dt) not in (int,float) or not math.isfinite(dt) or not 0<dt<=.020000001 or type(channel11) is not int or not 0<=channel11<=0o77777 or type(enabled) is not bool:raise ValueError('Valid SPS time, channel word and authority required')
        c=self.config;command=bool(channel11&0o10000) and enabled and c['armed'];target=float(command);tau=c['rise_s'] if command else c['fall_s']
        def response(t):return target+(self.fraction-target)*math.exp(-t/tau),target*t+(self.fraction-target)*tau*(-math.expm1(-t/tau))
        end,area=response(dt);area=max(0.,area);ratio=c['mixture_ratio'];fuel_usable=self.fuel*(1+ratio);oxidizer_usable=self.oxidizer*(1+ratio)/ratio;usable=min(fuel_usable,oxidizer_usable)
        burned=area*self.flow
        if burned>usable:
            lo,hi=0.,dt
            for _ in range(52):
                mid=(lo+hi)/2
                if max(0.,response(mid)[1])*self.flow<usable:lo=mid
                else:hi=mid
            area=usable/self.flow;burned=usable;end=0.
        fuel=burned/(1+ratio);oxidizer=burned*ratio/(1+ratio)
        self.fuel=max(0.,self.fuel-fuel);self.oxidizer=max(0.,self.oxidizer-oxidizer)
        if usable==burned:
            if fuel_usable<=oxidizer_usable:self.fuel=0.
            else:self.oxidizer=0.
            # Clamp sub-roundoff inventory; the nonlimiting tank stays present.
            if self.fuel<1e-12:self.fuel=0.
            if self.oxidizer<1e-12:self.oxidizer=0.
        impulse=area*c['thrust_n'];force=[v*impulse/dt for v in self.direction]
        torque=cross(self.location,force)
        if self.tvc:
            pitch,yaw=self.tvc.step(dt,enabled)
            force,torque=self.wrench(pitch+self.bias[0],yaw+self.bias[1],impulse/dt)
        self.fraction=end;self.seconds+=dt;self.impulse+=impulse;self.burned+=burned;self.command=command
        return dict(force_body_n=force,torque_body_nm=torque,burned_kg=burned,impulse_ns=impulse)
    def snapshot(self):
        return dict(seconds=self.seconds,fuel_kg=self.fuel,oxidizer_kg=self.oxidizer,pressure_fraction=self.fraction,command=self.command,burned_kg=self.burned,impulse_ns=self.impulse,
                    configuration=copy.deepcopy(self.config),flight_calibration_verified=False,tvc_modeled=self.tvc is not None,tvc=self.tvc.snapshot() if self.tvc else None)

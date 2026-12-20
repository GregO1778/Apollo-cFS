"""Ideal sampled IU kinematics into normal-fine LVDA navigation inputs.

Uses rigid mount velocity changes minus trapezoidal local gravity to estimate
specific-force increments. This includes rotational/release velocity effects,
but is not a calibrated integrating gyro, servo or conversion-time model.
"""
import copy,math
from reference_frames import rotate,inverse,vector
from st124_geometry import St124Geometry
from lvda_accelerometers import Accelerometers
from lvda_resolvers import ideal_inputs,sampled_backup_inputs,ideal_count,pack
from rigid_body import cross,mv

FINE_PIO_WORDS=(0o223250152,0o353257152)


class IdealSaturnNavigation:
    def __init__(self,*,component,offset_m,base_to_body,platform_to_inertial,
                 encoder_signs,encoder_zero_rad,platform_to_counter,initial_words,phase_m_s,provenance,allow_sampled_backup=False,request_driven_resolvers=False):
        if component not in ('payload','SIC_dry','SII_dry','SIVB_dry','SII_AFT'):raise ValueError('Rigid instrument mount required')
        if not isinstance(provenance,str) or not provenance.strip():raise ValueError('Navigation configuration provenance required')
        if type(allow_sampled_backup) is not bool:raise ValueError('Explicit Boolean sampled-backup selection required')
        if type(request_driven_resolvers) is not bool:raise ValueError('Explicit Boolean resolver multiplexer selection required')
        self.request_driven_resolvers=request_driven_resolvers
        self.allow_sampled_backup=allow_sampled_backup;self.backup_axes=(False,False,False)
        self.component=component;self.offset=vector(offset_m,3,'IU offset');self.provenance=provenance
        self.geometry=St124Geometry(base_to_body,platform_to_inertial,encoder_signs,encoder_zero_rad)
        if not isinstance(platform_to_counter,list) or len(platform_to_counter)!=3:raise ValueError('Explicit platform-to-counter basis required')
        self.counter_basis=[vector(row,3,'Counter basis row') for row in platform_to_counter]
        for i in range(3):
            for j in range(3):
                if abs(sum(x*y for x,y in zip(self.counter_basis[i],self.counter_basis[j]))-int(i==j))>1e-10:raise ValueError('Orthonormal counter basis required')
        if sum(x*y for x,y in zip(cross(*self.counter_basis[:2]),self.counter_basis[2]))<1-1e-10:raise ValueError('Right-handed counter basis required')
        self.counters=Accelerometers(initial_words,phase_m_s);self.previous=None;self.cycle=-1;self.fault=None
        self.specific_dv=[0.,0.,0.];self.angles=[0.,0.,0.]

    def sample(self,plant,cycle,pio_words):
        if self.fault:raise ValueError(self.fault)
        candidate=copy.deepcopy(self)
        try:result=candidate._sample(plant,cycle,pio_words)
        except (ValueError,TypeError,OverflowError) as error:self.fault=str(error);raise ValueError(self.fault) from error
        self.__dict__.update(candidate.__dict__);return result

    def _sample(self,plant,cycle,pio_words):
        if type(cycle) is not int or cycle<0 or cycle<=self.cycle:raise ValueError('Strictly increasing original sample cycles required')
        if abs(plant.seconds-cycle*168/2048000)>1e-8:raise ValueError('Vehicle and LVDC sample times differ')
        # The original initialization has not installed these words at t=0.
        # After two seconds, changed operands mean this adapter is unsupported.
        if not self.allow_sampled_backup and plant.seconds>=2 and tuple(pio_words)!=FINE_PIO_WORDS:raise ValueError(f'Original program left normal fine resolver mode at {plant.seconds}: {[oct(x) for x in pio_words]}')
        point=plant.point_state(self.component,self.offset)
        self.angles=self.geometry.angles(point['body_to_inertial'])
        gravity=plant.gravity.acceleration(point['position_m'])
        if self.previous is not None:
            dt=point['seconds']-self.previous['seconds']
            # cpu_step completes multi-cycle instructions. Use the existing
            # cFS barrier's 1 ms completion tolerance, not a one-cycle bound.
            if not 0<dt<=.021:raise ValueError(f'Navigation sample interval {dt!r} exceeds the 20 ms barrier plus 1 ms completion tolerance')
            dv=[v-u-.5*dt*(g+h) for v,u,g,h in zip(point['velocity_m_s'],self.previous['velocity_m_s'],gravity,self.previous['gravity'])]
            dv=rotate(inverse(self.geometry.platform),dv)
            self.counters.integrate([[x,x] for x in mv(self.counter_basis,dv)])
            self.specific_dv=[a+b for a,b in zip(self.specific_dv,dv)]
        elif cycle!=0:raise ValueError('Initialize the navigation link at cycle zero')
        self.previous={**point,'gravity':gravity};self.cycle=cycle
        degrees=[math.degrees(a) for a in self.angles]
        if self.allow_sampled_backup and plant.seconds>=2:
            resolvers,self.backup_axes=sampled_backup_inputs(degrees,pio_words)
        else:resolvers=ideal_inputs(degrees)
        if self.request_driven_resolvers:
            resolvers=[]
            for mode in (False,True):
                for axis,angle in enumerate(degrees):
                    count=ideal_count(angle,backup=mode)
                    resolvers.append(dict(bank=axis+3*int(mode),value=pack(count,count)))
        return self.counters.sample(cycle)+resolvers

    def snapshot(self):
        return dict(cycle=self.cycle,fault=self.fault,sampled_backup_enabled=self.allow_sampled_backup,request_driven_resolvers=self.request_driven_resolvers,backup_axes=list(self.backup_axes),component=self.component,offset_m=self.offset[:],
                    angles_rad=self.angles[:],specific_delta_velocity_platform_m_s=self.specific_dv[:],
                    counters=self.counters.snapshot(),provenance=self.provenance,
                    flight_calibration_verified=False,physical_conversion_verified=False)

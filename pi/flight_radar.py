"""Ideal echoes encoded for Luminary210; not an instrument calibration model.

Constants: bundled CONTROLLED_CONSTANTS.agc pp.42–43 and P20-P25.agc
RADAREAD pp.571–574, LRS22.1 p.588. Coordinate frame is navigation base.
"""
import math
import copy
from radar_electronics import RadarElectronics
from rendezvous_receiver import RendezvousReceiver,echo_observables
from landing_radar_beams import LandingRadarBeams
from rigid_body import cross
from reference_frames import quaternion, rotate, inverse, vector, multiply
from antenna_acquisition import AntennaAcquisition
from radar_geometry import surface_range, rendezvous, OrbitTarget

FT = .3048
BEAMS = {
    1: {7: [-.7147168647, -.0731086602, -.6955824372],
        4: [.9135454576, .0425155563, .4045084971],
        5: [0, .9945218954, -.1045284632],
        6: [-.4067366430, .0954915028, .9085409600]},
    2: {7: [-.9374036070, -.0364014993, -.3463371311],
        4: [1, 0, 0], 5: [0, .9945218954, -.1045284632],
        6: [0, .1045284632, .9945218954]},
}

def sample(selection, count, high=False):
    good = count is not None and math.isfinite(count) and 0 <= count <= 32767
    return dict(command='radar_sample', selection=selection,
                word=int(math.floor(count+.5)) if good else 0,
                good=good, high_scale=high)

class FlightRadar:
    def __init__(self, config, mu=None, radius=None, terrain=None,gravity=None):
        if not isinstance(config, dict) or set(config)-{'navigation_to_body','position','target_position_m','target_velocity_m_s','rendezvous_acquisition','target_motion','surface_rotation_rad_s','electronics','landing_aperture_body_m','rendezvous_aperture_body_m','target_boresight_inertial','landing_beams','rendezvous_receiver'}:
            raise ValueError('Invalid radar configuration')
        self.landing_aperture=vector(config['landing_aperture_body_m'],3,'Radar aperture offset') if 'landing_aperture_body_m' in config else None
        if self.landing_aperture and math.hypot(*self.landing_aperture)>20:raise ValueError('Radar aperture outside vehicle envelope')
        self.rendezvous_aperture=vector(config['rendezvous_aperture_body_m'],3,'Rendezvous aperture offset') if 'rendezvous_aperture_body_m' in config else None
        if self.rendezvous_aperture and math.hypot(*self.rendezvous_aperture)>20:raise ValueError('Rendezvous aperture outside vehicle envelope')
        self.target_boresight=vector(config['target_boresight_inertial'],3,'Target antenna boresight') if 'target_boresight_inertial' in config else None
        if self.target_boresight:
            length=math.hypot(*self.target_boresight)
            if not length:raise ValueError('Nonzero target antenna boresight required')
            self.target_boresight=[x/length for x in self.target_boresight]
        self.mount = quaternion(config.get('navigation_to_body', [1,0,0,0]))
        self.position = config.get('position',1)
        if type(self.position)!=int or self.position not in (1,2):raise ValueError('Radar position must be 1 or 2')
        self.target = vector(config['target_position_m'],3,'Radar target') if 'target_position_m' in config else None
        self.target_velocity = vector(config.get('target_velocity_m_s',[0,0,0]),3,'Radar target velocity')
        if self.target is None and 'target_velocity_m_s' in config:raise ValueError('Target velocity requires a target position')
        motion=config.get('target_motion','constant_velocity')
        if motion not in ('constant_velocity','spherical_gravity','external'):raise ValueError('Unknown radar target motion')
        if 'target_motion' in config and self.target is None:raise ValueError('Target motion requires a target position')
        self.external_target=motion=='external';self.external_seconds=None
        self.orbit=OrbitTarget(self.target,self.target_velocity,mu,radius,gravity) if motion=='spherical_gravity' else None
        self.last = []
        self.terrain=terrain
        self.landing_beams=LandingRadarBeams(config['landing_beams'],terrain) if 'landing_beams' in config else None
        if self.landing_beams and self.landing_beams.config['position']!=self.position:raise ValueError('Beam calibration antenna position mismatch')
        self.surface_rotation=vector(config.get('surface_rotation_rad_s',[0,0,0]),3,'Surface rotation')
        if math.sqrt(sum(x*x for x in self.surface_rotation))>1:raise ValueError('Surface rotation outside bench range')
        self.electronics=RadarElectronics(config['electronics']) if 'electronics' in config else None
        self.last_time=None
        self.landing_available=True;self.landing_powered=True
        self.acquisition=AntennaAcquisition(config['rendezvous_acquisition']) if 'rendezvous_acquisition' in config else None
        if self.acquisition and self.acquisition.transponder and self.target_boresight is None:raise ValueError('Cooperative link requires explicit target antenna orientation')
        if self.target_boresight is not None and (not self.acquisition or not self.acquisition.transponder):raise ValueError('Target antenna orientation requires cooperative link')
        if self.acquisition and self.target is None:raise ValueError('Acquisition model requires a rendezvous target')
        self.receiver=RendezvousReceiver(config['rendezvous_receiver']) if 'rendezvous_receiver' in config else None
        if self.receiver and (not self.acquisition or not self.acquisition.electronics):raise ValueError('Rendezvous receiver requires explicit acquisition and tracking electronics')
        self.receiver_faults=dict(phase_errors=[0.,0.,0.],frequency_error=0.,tone_valid=[True,True,True],cycle_slip=False)

    def update_target(self,seconds,position,velocity,boresight_inertial=None):
        if not self.external_target:raise ValueError('External target ownership must be configured')
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<0 or self.external_seconds is not None and seconds<=self.external_seconds:
            raise ValueError('Strictly advancing finite target timestamp required')
        if self.last_time is not None and seconds<=self.last_time:raise ValueError('Cannot replace an observed target state')
        p=vector(position,3,'External target position');v=vector(velocity,3,'External target velocity')
        b=None
        if self.acquisition and self.acquisition.transponder:
            b=vector(boresight_inertial,3,'External transponder orientation');n=math.hypot(*b)
            if not n:raise ValueError('Nonzero external transponder boresight required')
            b=[x/n for x in b]
        elif boresight_inertial is not None:raise ValueError('Target orientation requires a cooperative link')
        self.target=p;self.target_velocity=v;self.external_seconds=seconds
        if b is not None:self.target_boresight=b

    @property
    def lgc_controlled(self):
        return bool(self.acquisition and self.acquisition.control)

    def bind_lgc(self,lm):
        if self.lgc_controlled:self.acquisition.control.bind(lm)

    def set_rendezvous_hardware(self,seconds,*,powered=None,failed_gyro_axes=None,failed_gyromotors=None,gyro_selection=None):
        if not self.acquisition or not self.acquisition.electronics:raise ValueError('Explicit rendezvous electronics model required')
        # Independent radar supply; never infer it from the PGNS/AGS power bus.
        self.acquisition.electronics.set_hardware(seconds,powered=powered,failed_axes=failed_gyro_axes,failed_gyromotors=failed_gyromotors,gyro_selection=gyro_selection)
        if powered is False or failed_gyro_axes is not None and any(failed_gyro_axes) or failed_gyromotors is not None or gyro_selection is not None:
            self.acquisition.valid=False;self.acquisition.locked=False;self.acquisition.since=None

    def set_rendezvous_receiver_faults(self,*,phase_errors=None,frequency_error=None,tone_valid=None,cycle_slip=None):
        if not self.receiver:raise ValueError('Explicit receiver model required')
        update={}
        if phase_errors is not None:update['phase_errors']=vector(phase_errors,3,'Measured tone phase errors')
        if frequency_error is not None:
            if type(frequency_error) not in (int,float) or not math.isfinite(frequency_error):raise ValueError('Finite measured frequency error required')
            update['frequency_error']=frequency_error
        if tone_valid is not None:
            if not isinstance(tone_valid,list) or len(tone_valid)!=3 or any(type(x)is not bool for x in tone_valid):raise ValueError('Three explicit tone flags required')
            update['tone_valid']=tone_valid[:]
        if cycle_slip is not None:
            if type(cycle_slip)is not bool:raise ValueError('Explicit detected cycle-slip flag required')
            update['cycle_slip']=cycle_slip
        self.receiver_faults.update(update)

    def resolver_feedback(self,seconds):
        return self.acquisition.control.feedback(seconds,self.acquisition.gimbal.angles,powered=self.acquisition.electronics.powered if self.acquisition.electronics else True) if self.lgc_controlled else [0,0]

    def readings(self, position, velocity, attitude, radius, elapsed, body_rate=None):
        if type(elapsed) not in (int,float) or not math.isfinite(elapsed) or elapsed<0 or self.last_time is not None and elapsed<self.last_time:raise ValueError('Radar time must be finite and monotonic')
        if self.external_target and (self.external_seconds is None or abs(elapsed-self.external_seconds)>1e-9):raise ValueError('Fresh external target state required at the radar observation time')
        position=vector(position,3,'Radar observer position');velocity=vector(velocity,3,'Radar observer velocity');attitude=quaternion(attitude)
        rr_position=position[:];rr_velocity=velocity[:]
        if self.rendezvous_aperture is not None:
            rate=vector(body_rate,3,'Rendezvous aperture body angular rate')
            arm=rotate(attitude,self.rendezvous_aperture);spin=rotate(attitude,cross(rate,self.rendezvous_aperture))
            rr_position=[a+b for a,b in zip(position,arm)];rr_velocity=[a+b for a,b in zip(velocity,spin)]
        if self.landing_aperture is not None:
            rate=vector(body_rate,3,'Radar aperture body angular rate')
            arm=rotate(attitude,self.landing_aperture);spin=rotate(attitude,cross(rate,self.landing_aperture))
            position=[a+b for a,b in zip(position,arm)];velocity=[a+b for a,b in zip(velocity,spin)]
        beams={k:rotate(attitude,rotate(self.mount,v)) for k,v in BEAMS[self.position].items()}
        terrain_echo=self.terrain.ray(position,beams[7],elapsed) if self.terrain else None
        distance=(terrain_echo['distance_m'] if terrain_echo and terrain_echo['radar_return'] else None) if self.terrain else surface_range(position,beams[7],radius)
        integrated=None
        if self.landing_beams:
            if self.landing_beams.config['position']!=self.position:raise ValueError('Beam calibration antenna position mismatch')
            integrated=self.landing_beams.evaluate(position,velocity,multiply(attitude,self.mount),self.terrain,elapsed)
            distance=integrated['range_m']
        high=distance is not None and distance/(1.079*FT)>32767
        if integrated is not None and integrated.get('altimeter_fm') is not None:
            high=integrated['altimeter_fm']['high_scale']
        result=[sample(7,None if distance is None else distance/(1.079*FT*(5 if high else 1)),high)]
        surface_velocity=[0.,0.,0.]
        if distance is not None:
            norm=math.sqrt(sum(x*x for x in beams[7]))
            footprint=[position[i]+distance*beams[7][i]/norm for i in range(3)]
            surface_velocity=terrain_echo['velocity_m_s'] if terrain_echo else cross(self.surface_rotation,footprint)
        # Luminary's LRSPEED subtracts 12288; velocity signs follow VX/Y/ZSCAL.
        for selection, scale in ((4,-.644*FT),(5,1.212*FT),(6,.8668*FT)):
            projected=sum((velocity[i]-surface_velocity[i])*beams[selection][i] for i in range(3))
            if integrated is not None:
                recovered=integrated['velocity_navigation_m_s']
                projected=None if recovered is None else sum(recovered[i]*BEAMS[self.position][selection][i] for i in range(3))
                # Velocity lock is independent of the separate altitude channel.
                result.append(sample(selection,None if projected is None else 12288+projected/scale))
            else:
                result.append(sample(selection,None if distance is None else 12288+projected/scale))
        if self.target is None:
            result.extend([sample(1,None),sample(2,None)])
        else:
            target=self.target[:] if self.external_target else [self.target[i]+self.target_velocity[i]*elapsed for i in range(3)]
            target_velocity=self.target_velocity
            if self.orbit:target,target_velocity=self.orbit.advance_to(elapsed)
            echo=rendezvous(rr_position,rr_velocity,target,target_velocity)
            # A target hidden by the Moon supplies no valid return.
            obstruction=surface_range(rr_position,echo['line_of_sight'],radius)
            visible=obstruction is None or obstruction>echo['range_m']
            if self.terrain:
                terrain_obstruction=self.terrain.ray(rr_position,echo['line_of_sight'],elapsed)
                if terrain_obstruction and terrain_obstruction['distance_m']<=echo['range_m']:visible=False
            if self.acquisition:
                target_error=math.degrees(math.acos(max(-1.,min(1.,-sum(x*y for x,y in zip(self.target_boresight,echo['line_of_sight'])))))) if self.target_boresight is not None else None
                visible=self.acquisition.update(elapsed,rotate(inverse(attitude),echo['line_of_sight']),echo['range_m'],visible,target_error,body_rate)
            measured_range=echo['range_m'];measured_rate=echo['range_rate_m_s']
            if self.receiver:
                faults=self.receiver_faults
                phases,frequency=echo_observables(echo['range_m'],echo['range_rate_m_s'],self.receiver.config['frequency_per_rate_hz_per_m_s'],faults['phase_errors'],faults['frequency_error'])
                received=self.receiver.measure(elapsed,phases,frequency,signal_good=visible,powered=self.acquisition.electronics.powered,tone_valid=faults['tone_valid'],cycle_slip=faults['cycle_slip'])
                visible=visible and received['good'];measured_range=received['range_m'];measured_rate=received['range_rate_m_s']
            high=measured_range is not None and measured_range/(9.38*FT)>32767
            result.extend([sample(1,measured_range/(9.38*FT*(8 if high else 1)) if visible else None,high),
                           sample(2,17000-measured_rate/(.6278*FT) if visible else None)])
        if not self.landing_available or not self.landing_powered:
            # Loss of LR supply clears tracker state. Reconnection must acquire
            # fresh returns; powered-down time cannot satisfy the lock dwell.
            if self.landing_beams:
                self.landing_beams=LandingRadarBeams(self.landing_beams.config,self.terrain)
            for row in result:
                if row['selection'] in (4,5,6,7):row['good']=False;row['word']=0
            if self.electronics:self.electronics.invalidate((4,5,6,7))
        if self.electronics:result=self.electronics.update(elapsed,result)
        # Hardware shares one data-good discrete across each measurement group.
        if not self.landing_available or not self.landing_powered:
            for s in result:
                if s['selection'] in (4,5,6,7):s['good']=False
        for group in ((1,2),(4,5,6)):
            if any(not s['good'] for s in result if s['selection'] in group):
                for s in result:
                    if s['selection'] in group:s['good']=False
        self.last=copy.deepcopy(result);self.last_time=elapsed
        return result

    def relocate(self,offset,landing_detached=False):
        offset=vector(offset,3,'Retained radar COM shift')
        if self.rendezvous_aperture is not None:self.rendezvous_aperture=[a-b for a,b in zip(self.rendezvous_aperture,offset)]
        if self.landing_aperture is not None and not landing_detached:self.landing_aperture=[a-b for a,b in zip(self.landing_aperture,offset)]

    def snapshot(self):
        return {'profile':'ideal-luminary-echoes',**({'rendezvous_aperture_body_m':self.rendezvous_aperture[:]} if self.rendezvous_aperture is not None else {}),**({'landing_aperture_body_m':self.landing_aperture[:]} if self.landing_aperture is not None else {}),**({'terrain':self.terrain.snapshot()} if self.terrain else {}),'position':self.position,'last_samples':copy.deepcopy(self.last),
                'electronics':self.electronics.snapshot() if self.electronics else None,
                **({'landing_beams':self.landing_beams.snapshot()} if self.landing_beams else {}),
                'surface_rotation_rad_s':self.surface_rotation[:],
                'surface_velocity_model':('independent weighted Doppler footprints' if self.landing_beams else 'terrain at altimeter footprint; common velocity for reconstructed components' if self.terrain else 'rigid sphere at altimeter footprint; common velocity for reconstructed components'),
                'calibrated':False,'antenna_tracking_modeled':bool(self.acquisition and self.acquisition.dynamics),'landing_radar_attached':self.landing_available,'landing_radar_powered':self.landing_powered,
                'rendezvous_acquisition':self.acquisition.snapshot() if self.acquisition else None,
                **({'rendezvous_receiver':self.receiver.snapshot(),'receiver_observation_faults':copy.deepcopy(self.receiver_faults)} if self.receiver else {}),
                'target_state':dict(seconds=self.external_seconds,position_m=self.target[:],velocity_m_s=self.target_velocity[:]) if self.external_target else self.orbit.snapshot() if self.orbit else None,
                'target_motion':'external powered vehicle' if self.external_target else ('unpowered configured gravity' if 'gravity' in self.orbit.snapshot() else 'unpowered spherical gravity') if self.orbit else 'prescribed constant velocity' if self.target else 'no rendezvous target'}

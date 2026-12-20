"""Nominal LM translation and sensor/electrical test model; GPL-2.0-or-later.

Body rotation is prescribed or uses caller-supplied inertia and torque;
optional fixed-COM mass properties account for propellant depletion.
neither mode is an Apollo alignment solution. See LUNAR-ENVIRONMENT.md.
"""
from gravity_field import GravityField
from ephemeris_gravity import EphemerisGravity,at as gravity_at
from landing_gear import LandingGear
from terrain_surface import TerrainSurface
from mass_properties import MassProperties
from fractions import Fraction
import math
import copy
from rigid_body import RigidBody,cross,separate as rigid_separate,assembly_inertia,tensor
from reference_frames import quaternion,vector,rotate,inverse,advance,AccelerometerCalibration,GyroscopeCalibration
from radar_geometry import surface_range
from flight_radar import FlightRadar
from staging import AttachedStage,ReleasedStage
from rcs_actuators import RcsActuators
from descent_engine import DescentEngine
from descent_gimbal import DescentGimbal
from ascent_engine import AscentEngine
from imu_fine_torquer import ImuFineTorquer
from imu_coarse_servo import ImuCoarseServo

MU=4.9028e12
RADIUS=1737400.0
THRUST=3500*4.4482216152605
ISP=310.0
G0=9.80665

class PulseMeter:
    def __init__(self,quantum,bias_hz=0):
        self.quantum=Fraction(str(quantum));self.bias=Fraction(bias_hz);self.remainder=Fraction(0);self.total=0
    def integrate(self,dv,dt):
        value=self.remainder+Fraction(str(dv))/self.quantum+self.bias*Fraction(str(dt))
        count=int(value);self.remainder=value-count;self.total+=count
        return count

class LunarEnvironment:
    def __init__(self,config):
        if not isinstance(config,dict):raise ValueError('Model configuration object required')
        if set(config)-{'ags_atca','flight_services','ces_sequence','central_body','third_body_ephemeris','imu_coarse_servo','staging_sequence','imu_fine_torquer','initial_propulsion','gravity','terrain','surface_rotation_rad_s','landing_gear','mass_properties','asa_gyro_calibration','ascent_engine','descent_gimbal','descent_engine','stage_interlocks','rcs','main_engine_control','main_engine_direction_body','altitude_m','vertical_m_s','position_m','velocity_m_s','initial_state_basis','instrument_locations','dry_mass_kg','fuel_kg','armed','body_to_inertial','stable_to_inertial','body_rate_rad_s','body_rate_start_s','pipa_calibration','asa_calibration','attached_mass_kg','attached_stage','radar','rigid_body'}:raise ValueError('Unknown model setting')
        central=config.get('central_body','moon')
        if central not in ('moon','earth'):raise ValueError('Known central body required')
        self.mu,self.radius,self.speed_limit=(3.986032e14,6378166.,12000.) if central=='earth' else (MU,RADIUS,3000.)
        values={**dict(altitude_m=10000,vertical_m_s=0,dry_mass_kg=2500,fuel_kg=2000,armed=False),**config}
        for key in ('altitude_m','vertical_m_s','dry_mass_kg','fuel_kg'):
            if type(values[key]) not in (int,float) or not math.isfinite(values[key]):raise ValueError('Finite model settings required')
        if not 1<=values['altitude_m']<=1e6 or abs(values['vertical_m_s'])>3000 or not 100<=values['dry_mass_kg']<=20000 or not 0<=values['fuel_kg']<=20000 or type(values['armed']) is not bool:
            raise ValueError('Model setting outside bench range')
        if 'gravity' in config and not isinstance(config['gravity'],dict):raise ValueError('Explicit gravity configuration object required')
        self.gravity=GravityField(self.mu,self.radius,config.get('gravity'))
        if 'third_body_ephemeris' in config:self.gravity=EphemerisGravity(self.mu,self.radius,config.get('gravity'),config['third_body_ephemeris'])
        self.config=values;self.position=[0.,0.,self.radius+values['altitude_m']];self.velocity=[0.,0.,float(values['vertical_m_s'])]
        state_fields={'position_m','velocity_m_s','initial_state_basis'}
        if state_fields & set(config):
            if not state_fields<=set(config) or {'altitude_m','vertical_m_s'} & set(config):raise ValueError('Explicit state requires position, velocity and basis without scalar initial state')
            if not isinstance(config['initial_state_basis'],str) or not config['initial_state_basis'].strip():raise ValueError('Initial state basis required')
            self.position=vector(config['position_m'],3,'Central-body inertial position')
            self.velocity=vector(config['velocity_m_s'],3,'Central-body inertial velocity')
            if not self.radius+1<=math.hypot(*self.position)<=self.radius+1e6 or math.hypot(*self.velocity)>self.speed_limit:raise ValueError('Explicit lunar state outside bench range')
            values.pop('altitude_m');values.pop('vertical_m_s')
        self.attitude=quaternion(config.get('body_to_inertial',[1,0,0,0]))
        self.stable=quaternion(config.get('stable_to_inertial',[1,0,0,0]))
        self.rate=vector(config.get('body_rate_rad_s',[0,0,0]),3,'Body angular rate')
        self.rate_start=config.get('body_rate_start_s',0)
        if type(self.rate_start) not in (int,float) or not math.isfinite(self.rate_start) or not 0<=self.rate_start<=3600:
            raise ValueError('Body rotation start must be finite and within one hour')
        if math.sqrt(sum(x*x for x in self.rate))>1:raise ValueError('Angular rate exceeds 1 rad/s bench limit')
        self.instrument_offsets={'pipa':[0.,0.,0.],'asa':[0.,0.,0.]}
        if 'instrument_locations' in config:
            locations=config['instrument_locations']
            if not isinstance(locations,dict) or set(locations)!={'pipa_body_m','asa_body_m','provenance'}:raise ValueError('Both instrument locations and provenance required')
            if not isinstance(locations['provenance'],str) or not locations['provenance'].strip():raise ValueError('Instrument location provenance required')
            for name in self.instrument_offsets:
                offset=vector(locations[name+'_body_m'],3,'Instrument offset')
                if math.hypot(*offset)>20:raise ValueError('Instrument offset exceeds 20 m bench limit')
                self.instrument_offsets[name]=offset
            if self.rate_start and any(any(r) for r in self.instrument_offsets.values()):raise ValueError('Offset instruments cannot use an instantaneous prescribed rotation start')
        self.rigid=None;self.external_torque=[0.,0.,0.];self.thrust_lever=[0.,0.,0.]
        self.external_wrench=dict(force_inertial_n=[0.,0.,0.],torque_body_nm=[0.,0.,0.])
        if 'rigid_body' in config:
            c=config['rigid_body']
            if not isinstance(c,dict) or set(c)!={'inertia_kg_m2','external_body_torque_nm','thrust_lever_body_m','provenance'}:raise ValueError('Complete rigid-body definition required')
            if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Inertia provenance required')
            if self.rate_start:raise ValueError('Rigid rotation cannot have a prescribed rate start')
            self.rigid=RigidBody(c['inertia_kg_m2'],self.attitude,self.rate)
            self.external_torque=vector(c['external_body_torque_nm'],3,'Body torque')
            self.thrust_lever=vector(c['thrust_lever_body_m'],3,'Thrust lever')
        if self.gravity.torques and not self.rigid:raise ValueError('Gravity-gradient torque requires rigid rotation')
        from lm_staging import LmStaging
        self.staging_sequence=LmStaging(config['staging_sequence']) if 'staging_sequence' in config else None
        if self.staging_sequence and 'attached_stage' not in config:raise ValueError('EDS staging requires an explicit attached stage')
        self.imu_coarse_servo=ImuCoarseServo(config['imu_coarse_servo']) if 'imu_coarse_servo' in config else None
        self.imu_fine_torquer=ImuFineTorquer(config['imu_fine_torquer']) if 'imu_fine_torquer' in config else None
        self.pipa_cal=AccelerometerCalibration(config.get('pipa_calibration',{}))
        self.engine_control=config.get('main_engine_control','ags')
        if self.engine_control not in ('ags','pgns','selected'):raise ValueError('Main engine control must be ags, pgns or selected')
        self.descent_engine=DescentEngine(config['descent_engine']) if 'descent_engine' in config else None
        if self.descent_engine and self.engine_control!='pgns' and not (self.engine_control=='selected' and 'manual_throttle_fraction' in self.descent_engine.config):raise ValueError('Descent-engine bench requires PGNS control')
        self.main_direction=vector(config.get('main_engine_direction_body',[0.,0.,1.]),3,'Main engine direction')
        if abs(math.hypot(*self.main_direction)-1)>1e-10:raise ValueError('Unit main engine direction required')
        self.descent_gimbal=DescentGimbal(config['descent_gimbal']) if 'descent_gimbal' in config else None
        if self.descent_gimbal and any(abs(a-b)>1e-10 for a,b in zip(self.main_direction,self.descent_gimbal.nominal)):raise ValueError('Gimbal and main engine nominal axes must agree')
        if self.descent_gimbal and (not self.descent_engine or not self.rigid):raise ValueError('Descent gimbal requires descent engine and rigid-body inertia')
        self.rcs=RcsActuators(config['rcs']) if 'rcs' in config else None
        if self.rcs and not self.rigid:raise ValueError('RCS actuators require rigid-body inertia')
        self.stage_interlocks=config.get('stage_interlocks')
        if self.stage_interlocks is not None:
            c=self.stage_interlocks
            if not isinstance(c,dict) or set(c)!={'require_engine_off','max_rcs_thrust_n','provenance'} or type(c['require_engine_off']) is not bool or not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Explicit stage interlocks and provenance required')
            if type(c['max_rcs_thrust_n']) not in (float,int) or not math.isfinite(c['max_rcs_thrust_n']) or c['max_rcs_thrust_n']<0:raise ValueError('Nonnegative stage jet threshold required')
        self.asa_cal=AccelerometerCalibration(config.get('asa_calibration',{}))
        self.asa_gyro_cal=GyroscopeCalibration(config['asa_gyro_calibration']) if 'asa_gyro_calibration' in config else None
        # FP8 GYCOM: input counter count * 64, ALS 1, binary scale -6.
        # One pulse is 2^-16 rad; 640 pulses/20 ms represents zero rate.
        self.asa_gyro=[PulseMeter(2**-16,32000) for _ in range(3)] if self.asa_gyro_cal else None
        self.attached=config.get('attached_mass_kg',0)
        if 'attached_stage' in config and 'attached_mass_kg' in config:raise ValueError('Choose one attached-stage definition')
        self.stage=AttachedStage(config['attached_stage']) if 'attached_stage' in config else None
        self.stage_owns_descent=bool(self.stage and self.stage.carries_descent_engine)
        initial_propulsion=config.get('initial_propulsion','descent')
        if initial_propulsion not in ('descent','ascent'):raise ValueError('Known initial propulsion configuration required')
        standalone_ascent=initial_propulsion=='ascent'
        if standalone_ascent and (self.stage or self.attached or self.descent_engine or self.descent_gimbal or 'ascent_engine' not in config):
            raise ValueError('Standalone ascent requires only retained ascent propulsion, with no descent stage')
        self.propulsion_detached=standalone_ascent
        from lm_ces_sequence import LmCesSequence
        self.ces_sequence=LmCesSequence(config['ces_sequence']) if 'ces_sequence' in config else None
        if self.ces_sequence and (not self.staging_sequence or not self.stage_owns_descent):raise ValueError('CES abort sequencing requires EDS and stage-owned descent propulsion')
        from ags_atca import AgsAtca
        self.ags_atca=AgsAtca(config['ags_atca']) if 'ags_atca' in config else None
        if self.ags_atca and not self.rcs:raise ValueError('ATCA requires physical RCS actuators')
        from lm_flight_services import LmFlightServices
        self.flight_services=LmFlightServices(config['flight_services']) if 'flight_services' in config else None
        if self.flight_services and not self.ces_sequence:raise ValueError('Flight services require explicit CES sequencing')
        self.ascent_engine=AscentEngine(config['ascent_engine']) if 'ascent_engine' in config else None
        if self.ascent_engine and not self.stage_owns_descent and not standalone_ascent:raise ValueError('Ascent handover requires stage-owned descent propulsion')
        if self.ascent_engine and self.rigid and not config.get('mass_properties'):raise ValueError('Ascent handover with rigid rotation requires variable mass properties; not implemented')
        if self.stage_owns_descent and not self.descent_engine:raise ValueError('Attached descent propulsion requires a descent-engine model')
        if self.stage_owns_descent and self.rigid and self.stage.fuel and not config.get('mass_properties'):
            raise ValueError('Stage-owned fuel with rigid rotation requires variable mass properties; not implemented')
        if self.stage:self.attached=self.stage.mass
        if self.stage and self.stage.rigid_separation and not self.rigid:raise ValueError('Rigid separation requires a rigid-body model')
        if self.rigid and self.attached and not (self.stage and self.stage.rigid_separation):raise ValueError('Rigid attached bodies require component inertias and separation geometry')
        if type(self.attached) not in (int,float) or not math.isfinite(self.attached) or not 0<=self.attached<=20000:raise ValueError('Invalid attached stage mass')
        self.separated=False;self.stage_events=[]
        self.released_body=None
        self.fuel=float(values['fuel_kg']);self.dry=float(values['dry_mass_kg']);self.armed=values['armed'];self.engine=False
        self.mass_properties=None;self.mass_geometry=None
        if 'mass_properties' in config:
            if not self.rigid:raise ValueError('Mass properties require rigid rotation')
            if isinstance(config['mass_properties'],dict) and 'source_dataset' in config['mass_properties']:
                from lm_nominal_mass import NominalLmMass
                if config['mass_properties'].get('vehicle_stage')=='landed':
                    from lm_landed_stack import StackMass as NominalLmMass
                self.mass_properties=NominalLmMass(config['mass_properties'],self.stage,self.dry)
            else:self.mass_properties=MassProperties(config['mass_properties'],self.stage,self.dry)
            expected=self.mass_properties.assembly(self.fuel,self.rcs.fuel if self.rcs else 0,self.stage.fuel if self.stage else 0,bool(self.attached))
            if any(abs(expected[i][j]-self.rigid.inertia[i][j])>1e-8*max(1,abs(expected[i][j])) for i in range(3) for j in range(3)):raise ValueError('Initial inertia does not match mass properties')
        if self.mass_properties and self.mass_properties.geometry is not None:
            if 'instrument_locations' not in config or not {'landing_aperture_body_m','rendezvous_aperture_body_m'}<=set(config.get('radar',{})):
                raise ValueError('Moving-center geometry requires explicit instrument and radar mounts')
            self.mass_geometry=self.mass_properties.state(self.fuel,self.rcs.fuel if self.rcs else 0,self.stage.fuel if self.stage else 0,bool(self.attached))
            self.initial_mass_center=self.mass_geometry['center_body_m'][:]
            if self.stage:
                c=self.stage.rigid_separation
                expected=[a-b for a,b in zip(self.mass_geometry['released']['center_body_m'],self.mass_geometry['retained']['center_body_m'])]
                if not c or any(abs(a-b)>1e-9 for a,b in zip(expected,c['com_separation_body_m'])):raise ValueError('Initial stage COM geometry mismatch')
                for name,part in (('retained','retained'),('released','released')):
                    if any(abs(c[name+'_inertia_kg_m2'][i][j]-self.mass_geometry[part]['inertia_kg_m2'][i][j])>1e-8*max(1.,abs(self.mass_geometry[part]['inertia_kg_m2'][i][j])) for i in range(3) for j in range(3)):raise ValueError('Initial stage inertia geometry mismatch')
        self.landing_gear=LandingGear(config['landing_gear']) if 'landing_gear' in config else None
        if self.landing_gear and not self.rigid:raise ValueError('Landing gear requires rigid rotation')
        if self.landing_gear and self.landing_gear.config['owner']=='attached_stage' and not self.stage:raise ValueError('Stage-owned landing gear requires an attached stage')
        self.pipa=[PulseMeter(.01) for _ in range(3)]
        self.asa=[PulseMeter(.003125*.3048,32000) for _ in range(3)]
        self.pending_pipa_dv=[0.,0.,0.];self.pending_asa_dv=[0.,0.,0.]
        self.steps=0;self.elapsed=0.;self.conflicting_commands=False
        # Contact and radar observe one physical ground rotation. Never let
        # independently supplied component configurations describe different Moons.
        radar_config=copy.deepcopy(config.get('radar',{}))
        rotations=[]
        if 'surface_rotation_rad_s' in config:rotations.append(vector(config['surface_rotation_rad_s'],3,'Surface rotation'))
        if self.landing_gear:rotations.append(self.landing_gear.rotation)
        if 'surface_rotation_rad_s' in radar_config:rotations.append(vector(radar_config['surface_rotation_rad_s'],3,'Radar surface rotation'))
        if rotations and any(any(abs(a-b)>1e-15 for a,b in zip(rotations[0],r)) for r in rotations[1:]):raise ValueError('Contact and radar must use the same surface rotation')
        self.surface_rotation=rotations[0][:] if rotations else [0.,0.,0.]
        if rotations:radar_config['surface_rotation_rad_s']=self.surface_rotation[:]
        self.terrain=TerrainSurface(config['terrain'],self.surface_rotation) if 'terrain' in config else None
        self.radar=FlightRadar(radar_config,self.mu,self.radius,self.terrain,self.gravity)
    @property
    def seconds(self):
        return self.elapsed

    @property
    def body(self):
        if self.rigid is None:raise ValueError('Docking requires physical LM rigid-body rotation')
        return self.rigid

    def set_external_wrench(self,force_inertial_n,torque_body_nm):
        # Held at the physical coupling boundary, expressed about the current
        # retained vehicle COM. Validate both inputs before changing either.
        force=vector(force_inertial_n,3,'External force')
        torque=vector(torque_body_nm,3,'External torque')
        if any(torque) and self.rigid is None:raise ValueError('External torque requires rigid rotation')
        self.external_wrench=dict(force_inertial_n=force,torque_body_nm=torque)

    def snapshot(self):
        return dict(**({'guidance_recovery_history':copy.deepcopy(self.guidance_recovery_history)} if hasattr(self,'guidance_recovery_history') else {}),**({'guidance_quarantine':copy.deepcopy(self.guidance_quarantine)} if getattr(self,'guidance_quarantine',None) is not None else {}),**({'ags_atca':self.ags_atca.snapshot()} if self.ags_atca else {}),**({'flight_services':self.flight_services.snapshot()} if self.flight_services else {}),**({'ces_sequence':self.ces_sequence.snapshot()} if self.ces_sequence else {}),**({'staging_sequence':self.staging_sequence.snapshot()} if self.staging_sequence else {}),**({'gravity':self.gravity.snapshot()} if self.gravity.config is not None or isinstance(self.gravity,EphemerisGravity) else {}),**({'mass_geometry':dict(**copy.deepcopy(self.mass_geometry),model=getattr(self.mass_properties,'description','fixed material centers; symmetric distributed mass removal'),flight_calibration_verified=False)} if self.mass_geometry else {}),**({'terrain':self.terrain.snapshot()} if self.terrain else {}),**({'landing_gear':self.landing_gear.snapshot()} if self.landing_gear else {}),profile='nominal-lm-translation',configuration=self.config,seconds=self.elapsed,position_m=self.position[:],velocity_m_s=self.velocity[:],
                    altitude_m=math.sqrt(sum(x*x for x in self.position))-self.radius,fuel_kg=self.fuel,engine_on=self.engine,
                    main_engine_control=self.engine_control,rcs=self.rcs.snapshot() if self.rcs else None,
                    external_wrench=copy.deepcopy(self.external_wrench),
                    descent_engine=self.descent_engine.snapshot() if self.descent_engine else None,
                    **({'descent_gimbal':self.descent_gimbal.snapshot()} if self.descent_gimbal else {}),
                    **({'propulsion_attachment':dict(owner='released-stage' if self.propulsion_detached else 'attached-stage',connected=not self.propulsion_detached and not bool(self.staging_sequence and self.staging_sequence.deadfaced),stage_fuel_kg=self.stage.fuel,retained_fuel_kg=self.fuel,ascent_engine_available=bool(self.ascent_engine))} if self.stage_owns_descent else {}),
                    **({'ascent_engine':self.ascent_engine.snapshot()} if self.ascent_engine else {}),
                    conflicting_engine_commands=self.conflicting_commands,pipa_pulses=[m.total for m in self.pipa],asa_pulses=[m.total for m in self.asa],
                    **({'asa_gyro':dict(pulses_xyz=[m.total for m in self.asa_gyro],quantum_rad=2**-16,zero_rate_hz=32000,physical_calibration_validated=False)} if self.asa_gyro else {}),
                    **({'imu_coarse_servo':self.imu_coarse_servo.snapshot()} if self.imu_coarse_servo is not None else {}),
                    **({'imu_fine_torquer':self.imu_fine_torquer.snapshot()} if self.imu_fine_torquer is not None else {}),
                    full_mission_validated=False,alignment='Rigid rotation with supplied mass properties; not flight alignment' if self.rigid else 'Quaternion body and stable-member frames; prescribed rotation, not flight alignment',
                    rigid_body=self.rigid.snapshot() if self.rigid else None,
                    sensor_location_model='body-fixed supplied offsets with rotational acceleration and gravity gradient' if 'instrument_locations' in self.config else 'instantaneous vehicle COM',
                    instrument_offsets_body_m=copy.deepcopy(self.instrument_offsets),
                    thrust_lever_body_m=self.thrust_lever[:],
                    body_to_inertial=self.attitude[:],stable_to_inertial=self.stable[:],body_rate_rad_s=self.rate[:],
                    attached_mass_kg=self.attached,stage_events=list(self.stage_events),
                    released_body=self.released_body.snapshot() if self.released_body else None,
                    ideal_radar_range_m=surface_range(self.position,rotate(self.attitude,[0,0,-1]),self.radius),
                    radar_connected_to_agc=True,radar=self.radar.snapshot())

    def _move_mass_center(self,state):
        """Remove co-rotating material without moving any retained physical mount.

        Velocity is the mass-weighted material velocity, not the derivative of
        the moving geometric centroid. A centroid shift is not a sensor impulse.
        Symmetric half removals bracket the fixed-mass dynamics slice.
        """
        delta=[a-b for a,b in zip(state['center_body_m'],self.mass_geometry['center_body_m'])]
        displacement=rotate(self.attitude,delta);velocity=rotate(self.attitude,cross(self.rate,delta))
        next_position=[a+b for a,b in zip(self.position,displacement)]
        if self.terrain:
            if self.terrain.contact(next_position,self.elapsed)['clearance_m']<=0:raise ValueError('Relocated vehicle COM intersects terrain')
        elif math.hypot(*next_position)<=self.radius:raise ValueError('Relocated vehicle COM intersects reference surface')
        self.position=next_position
        self.velocity=[a+b for a,b in zip(self.velocity,velocity)]
        self.instrument_offsets={name:[a-b for a,b in zip(offset,delta)] for name,offset in self.instrument_offsets.items()}
        self.thrust_lever=[a-b for a,b in zip(self.thrust_lever,delta)]
        if self.rcs:
            self.rcs.relocate(delta)
            self.rcs.last_torque=[a-b for a,b in zip(self.rcs.last_torque,cross(delta,self.rcs.last_force))]
        self.radar.relocate(delta,not self.radar.landing_available)
        if self.landing_gear and self.landing_gear.attached:
            last=copy.deepcopy(self.landing_gear.last)
            self.landing_gear.relocate(delta)
            if last is not None:
                last['torque_body_nm']=[a-b for a,b in zip(last['torque_body_nm'],cross(delta,last['force_body_n']))]
                self.landing_gear.last=last
        self.rigid.inertia,self.rigid.factor=tensor(state['inertia_kg_m2'])
        self.mass_geometry=state
        return delta

    def radar_samples(self):
        return self.radar.readings(self.position,self.velocity,self.attitude,self.radius,self.elapsed,self.rate)
    def separate(self):
        if self.staging_sequence is not None:raise ValueError('Use EDS contacts; direct separation bypasses configured staging')
        # Model mutations commit together. This is not transport rollback.
        candidate=copy.deepcopy(self)
        candidate._separate()
        self.__dict__.update(candidate.__dict__)
    def _separate(self):
        if self.separated or not self.attached:raise ValueError('No attached stage remains')
        if self.flight_services and not self.flight_services.stage_ready:raise ValueError('Ascent supply required before structural release')
        if self.stage_owns_descent and (self.engine or self.descent_engine.force>0 or self.descent_engine.level>0):
            raise ValueError('Descent propulsion must finish shutdown before releasing an unpowered stage')
        if self.stage_interlocks:
            if self.stage_interlocks['require_engine_off'] and self.engine:raise ValueError('Stage interlock: main engine still operating')
            if self.rcs and sum(j['level']*j['thrust_n'] for j in self.rcs.jets)>self.stage_interlocks['max_rcs_thrust_n']:raise ValueError('Stage interlock: RCS valves not quiet')
        released_rotation=None;released_position=self.position[:]
        if self.stage and self.stage.rigid_separation:
            c=self.stage.rigid_separation;mass=self.dry+self.fuel+(self.rcs.fuel if self.rcs else 0)
            if self.mass_properties:
                c=copy.deepcopy(c)
                c['retained_inertia_kg_m2'],c['released_inertia_kg_m2']=self.mass_properties.components(self.fuel,self.rcs.fuel if self.rcs else 0,self.stage.fuel)
            if self.mass_geometry:
                c['com_separation_body_m']=[a-b for a,b in zip(self.mass_geometry['released']['center_body_m'],self.mass_geometry['retained']['center_body_m'])]
                c['application_point_body_m']=[p-(a-b) for p,a,b in zip(c['application_point_body_m'],self.mass_geometry['center_body_m'],self.initial_mass_center)]
            result=rigid_separate(mass,self.attached,c['retained_inertia_kg_m2'],c['released_inertia_kg_m2'],c['com_separation_body_m'],c['application_point_body_m'],self.stage.impulse,self.position,self.velocity,self.attitude,self.rate)
            expected=result['assembly_inertia_kg_m2'];scale=max(abs(x) for row in expected for x in row)
            if any(abs(expected[i][j]-self.rigid.inertia[i][j])>1e-8*scale for i in range(3) for j in range(3)):raise ValueError('Assembly inertia does not match component masses and separation geometry')
            retained,released=result['retained'],result['released']
            if any(math.sqrt(sum(x*x for x in body['position_m']))<=self.radius for body in (retained,released)):raise ValueError('Separated COM intersects reference surface')
            next_rotation=RigidBody(retained['inertia_kg_m2'],self.attitude,retained['body_rate_rad_s'])
            released_rotation=RigidBody(released['inertia_kg_m2'],self.attitude,released['body_rate_rad_s'])
            delta=rotate(self.attitude,[x/mass for x in self.stage.impulse])
            event={'seconds':self.elapsed,'name':self.stage.config['name'],'released_mass_kg':self.attached,
                   'released_dry_mass_kg':self.stage.config['dry_mass_kg'],'released_fuel_kg':self.stage.fuel,
                   'retained_mass_kg':mass,'released_velocity_m_s':released['velocity_m_s'],
                   'landing_radar_detached':self.stage.config['carries_landing_radar'],'rigid_separation':result}
            # Construct and validate all release products before committing the event.
            released_candidate=ReleasedStage(event['name'],self.attached,released['position_m'],released['velocity_m_s'],self.elapsed,self.mu,self.radius,released_rotation,self.gravity)
            retained_offset=[-self.attached/(mass+self.attached)*x for x in c['com_separation_body_m']]
            offsets={name:[a-b for a,b in zip(offset,retained_offset)] for name,offset in self.instrument_offsets.items()} if 'instrument_locations' in self.config else copy.deepcopy(self.instrument_offsets)
            delta_rate=[a-b for a,b in zip(next_rotation.rate,self.rate)]
            # A fixed physical instrument stays at the same point during release.
            # Inherited rigid motion cancels; its impulse includes the spin jump.
            def instrument_impulse(name):
                spin=rotate(self.attitude,cross(delta_rate,offsets[name]))
                return [a+b for a,b in zip(delta,spin)]
            pipa_delta=self.pipa_cal.measure_delta_velocity(rotate(inverse(self.stable),instrument_impulse('pipa')))
            asa_delta=self.asa_cal.measure_delta_velocity(rotate(inverse(self.attitude),instrument_impulse('asa')))
            if 'instrument_locations' in self.config:self.instrument_offsets=offsets
            self.thrust_lever=[a-b for a,b in zip(self.thrust_lever,retained_offset)]
            if self.rcs:self.rcs.relocate(retained_offset)
            self.radar.relocate(retained_offset,event['landing_radar_detached'])
            if self.landing_gear and self.landing_gear.config['owner']=='retained':self.landing_gear.relocate(retained_offset)
            self.position=retained['position_m'];self.velocity=retained['velocity_m_s'];self.rigid=next_rotation;self.rate=self.rigid.rate[:]
            released_position=released['position_m'];self.stage.released=True
            self.pending_pipa_dv=pipa_delta
            self.pending_asa_dv=asa_delta
            if event['landing_radar_detached']:self.radar.landing_available=False
        elif self.stage:
            before=self.velocity[:]
            self.velocity,event=self.stage.release(self.dry+self.fuel+(self.rcs.fuel if self.rcs else 0),self.position,self.velocity,self.attitude,self.elapsed)
            delta=[self.velocity[i]-before[i] for i in range(3)]
            self.pending_pipa_dv=self.pipa_cal.measure_delta_velocity(rotate(inverse(self.stable),delta))
            self.pending_asa_dv=self.asa_cal.measure_delta_velocity(rotate(inverse(self.attitude),delta))
            if event['landing_radar_detached']:self.radar.landing_available=False
        else:event={'seconds':self.elapsed,'released_mass_kg':self.attached,'separation_impulse_n_s':0,
                    'name':'inert attached mass','released_velocity_m_s':self.velocity[:]}
        self.released_body=released_candidate if released_rotation else ReleasedStage(event['name'],self.attached,released_position,
            event['released_velocity_m_s'],self.elapsed,self.mu,self.radius,released_rotation,self.gravity)
        event['released_body_propagated']=True
        # A failed deadface actuator does not preserve conductors across the
        # actual cable cut and structural separation. Keep the failure visible
        # in EDS, while removing the physically departed electrical source.
        if self.flight_services and not self.flight_services.detached:
            self.flight_services.disconnect_descent(self.elapsed,physical_separation=True)
        if self.stage_owns_descent:
            self.propulsion_detached=True;self.engine=False
            if self.descent_gimbal:self.descent_gimbal.inhibited=True
            event['descent_propulsion_detached']=True
            event['descent_engine_at_release']=self.descent_engine.snapshot()
            event['descent_gimbal_at_release']=self.descent_gimbal.snapshot() if self.descent_gimbal else None
        if self.landing_gear and self.landing_gear.config['owner']=='attached_stage':self.landing_gear.attached=False
        self.attached=0;self.separated=True;self.stage_events.append(event)
        if self.mass_geometry:self.mass_geometry=self.mass_properties.state(self.fuel,self.rcs.fuel if self.rcs else 0,self.stage.fuel,False)
    def staging_power(self,channel,powered):
        if self.staging_sequence is None:raise ValueError('Configure EDS staging before applying supply changes')
        candidate=copy.deepcopy(self)
        candidate.staging_sequence.set_power(channel,powered)
        if candidate.staging_sequence.deadfaced and candidate.stage and candidate.stage.config.get('carries_landing_radar',False):candidate.radar.landing_powered=False
        self.__dict__.update(candidate.__dict__)

    def _guidance_supply_name(self):
        return 'ascent' if self.flight_services.transferred else 'descent'

    def isolate_guidance_power(self,*,allow_attached=False):
        """Explicit guidance-outage estimate; never cold-restarts a computer.

        Attached operation requires opt-in and fresh crew contacts on each coast.
        Independent CES/EDS and supply-transfer timers continue physically.

        The controller must stop stepping/delivering sensors to the original
        computers. This plant API only isolates loads and retains physical motion.
        """
        if type(allow_attached) is not bool:raise ValueError('Explicit attached-outage selection required')
        if getattr(self,'guidance_quarantine',None) is not None:raise ValueError('Guidance already quarantined')
        if not self.flight_services:raise ValueError('Configured flight supplies required')
        if not self.propulsion_detached and (not allow_attached or self.staging_sequence is None):raise ValueError('Post-separation ascent supply required unless attached outage is explicitly configured')
        if self.propulsion_detached and not self.flight_services.transferred:raise ValueError('Post-separation ascent supply required')
        candidate=copy.deepcopy(self)
        candidate.flight_services.supplies[candidate._guidance_supply_name()]['powered']=False
        if candidate.ags_atca:candidate.ags_atca.set_power(False,candidate.elapsed)
        if candidate.imu_fine_torquer is not None and candidate.imu_fine_torquer.response is not None:candidate.imu_fine_torquer.set_hardware(powered=False)
        if candidate.imu_coarse_servo is not None:candidate.imu_coarse_servo.set_hardware(powered=False)
        candidate.guidance_quarantine=dict(isolated_at_s=candidate.elapsed,navigation_valid=False,automatic_restart_permitted=False,sensor_delivery='disconnected',events=[dict(seconds=candidate.elapsed,event='guidance_supply_isolated')])
        if not candidate.propulsion_detached:candidate.guidance_quarantine.update(attached_outage=True,supply_at_isolation=candidate._guidance_supply_name())
        self.__dict__.update(candidate.__dict__)

    def declare_guidance_core_loss(self,computers):
        """Latch a declared integrity fault; ordinary outages do not erase core."""
        if not isinstance(computers,tuple) or not computers or len(set(computers))!=len(computers) or any(n not in ('LM','AGS') for n in computers):raise ValueError('Distinct LM/AGS core-loss targets required')
        candidate=copy.deepcopy(self)
        if getattr(candidate,'guidance_quarantine',None) is None:candidate.isolate_guidance_power()
        candidate.flight_services.supplies[candidate._guidance_supply_name()]['powered']=False
        if candidate.ags_atca:candidate.ags_atca.set_power(False,candidate.elapsed)
        if candidate.imu_fine_torquer is not None and candidate.imu_fine_torquer.response is not None:candidate.imu_fine_torquer.set_hardware(powered=False)
        if candidate.imu_coarse_servo is not None:candidate.imu_coarse_servo.set_hardware(powered=False)
        q=candidate.guidance_quarantine
        prior=set(q.get('core_loss',[]));lost=prior|set(computers)
        if lost!=prior:q['events'].append(dict(seconds=candidate.elapsed,event='guidance_core_loss',computers=sorted(set(computers))))
        q.update(core_loss=sorted(lost),sensor_delivery='cold_core_lost',navigation_valid=False,automatic_restart_permitted=False)
        self.__dict__.update(candidate.__dict__)

    def energize_quarantined_supply(self):
        """Power the isolated hardware for settling; do not release CPU reset."""
        if getattr(self,'guidance_quarantine',None) is None:raise ValueError('No isolated guidance supply')
        if any(e['event']=='guidance_supply_switch_on' for e in self.guidance_quarantine['events']):raise ValueError('New supply interruption requires a new isolation episode')
        candidate=copy.deepcopy(self);source=candidate.flight_services.supplies[candidate._guidance_supply_name()];already=source['powered'];source['powered']=True
        if not candidate.flight_services.power_available:raise ValueError('Supply cannot energize isolated hardware')
        if candidate.imu_fine_torquer is not None and candidate.imu_fine_torquer.response is not None:candidate.imu_fine_torquer.set_hardware(powered=True)
        if candidate.imu_coarse_servo is not None:candidate.imu_coarse_servo.set_hardware(powered=True)
        if not already:candidate.guidance_quarantine['events'].append(dict(seconds=candidate.elapsed,event='guidance_supply_energized'))
        self.__dict__.update(candidate.__dict__)

    def restore_quarantined_supply(self):
        if (getattr(self,'guidance_quarantine',None) or {}).get('core_loss'):raise ValueError('Cold-core loss requires explicit reinitialization; retained recovery is forbidden')
        if getattr(self,'guidance_quarantine',None) is None:raise ValueError('No isolated guidance supply')
        candidate=copy.deepcopy(self)
        candidate.flight_services.supplies[candidate._guidance_supply_name()]['powered']=True
        if not candidate.flight_services.can_sustain_guidance(.02):raise ValueError('Guidance supply restoration requires a sustainable source')
        if candidate.imu_fine_torquer is not None and candidate.imu_fine_torquer.response is not None:candidate.imu_fine_torquer.set_hardware(powered=True)
        if candidate.imu_coarse_servo is not None:candidate.imu_coarse_servo.set_hardware(powered=True)
        prior=[e for e in candidate.guidance_quarantine['events'] if e['event']=='guidance_supply_switch_on']
        if prior:
            if self.flight_services.supplies[self._guidance_supply_name()]['powered']:return
            raise ValueError('A second supply restoration requires a new recovery episode')
        candidate.guidance_quarantine['events'].append(dict(seconds=candidate.elapsed,event='guidance_supply_switch_on',available=True))
        self.__dict__.update(candidate.__dict__)

    def coast_without_guidance(self,dt,*,crew_contacts=None):
        """Advance truth dynamics with disconnected commands; discard sensor data.

        Configured valve shutdown tails remain physical. No computer cycles or
        sensor delivery occur here. Supply restoration does not reconnect controls.
        """
        if getattr(self,'guidance_quarantine',None) is None:raise ValueError('Explicit guidance isolation required')
        candidate=copy.deepcopy(self)
        # These are isolated interface levels, never writes into original CPUs.
        inputs=dict(channel30=0o77777,channel11=0,channel5=0,channel6=0,channel32=0o77777,input31=0o77777,ags_ports=[0o777777]*17)
        if candidate.guidance_quarantine.get('attached_outage'):
            from guidance_attached_outage import contacts
            physical=contacts(crew_contacts);inputs.update(physical);inputs['channel30']|=4
            candidate.guidance_quarantine['last_crew_contacts']=physical
            inputs['throttle']=dict(zip(('positive','negative','zero'),candidate.descent_engine.baseline or (0,0,0)))
            inputs['channel12']=0
            candidate._step_with_staging(dt,0o777777,inputs)
        else:
            if crew_contacts is not None:raise ValueError('Crew override requires explicit attached-outage mode')
            candidate._step_without_staging(dt,0o777777,inputs)
        self.__dict__.update(candidate.__dict__)

    def begin_cold_navigation(self,cores):
        """Admit powered sensors after observed boot; keep automatic control locked."""
        from cold_boot_qualification import assess
        q=getattr(self,'guidance_quarantine',None)
        if not q or q.get('core_loss')!=['AGS','LM'] or q.get('cold_boot'):raise ValueError('New paired cold boot required')
        result=assess(cores)
        if not result['passed']:raise ValueError('Cold boot verification failed: '+str(result['failures']))
        if not self.flight_services.can_sustain_guidance(.02):raise ValueError('Stable boot supply required')
        candidate=copy.deepcopy(self);q=candidate.guidance_quarantine
        if any(e['event']=='guidance_supply_switch_on' for e in q['events']):raise ValueError('Ambiguous cold supply restoration')
        q['cold_boot']=result;q['cold_initializing']=True
        q['events'].append(dict(seconds=candidate.elapsed,event='guidance_supply_switch_on',available=True))
        self.__dict__.update(candidate.__dict__)

    def recover_guidance_sensors(self,dt,*,crew_channel32=0o77777,crew_contacts=None):
        """Powered sensor reacquisition with centered manual-rate control only.

        Engineering recovery procedure: automatic computer outputs stay isolated;
        restored ATCA uses physical rates and centered RHC contacts to hold rate.
        """
        if getattr(self,'guidance_quarantine',None) is None:raise ValueError('Explicit guidance isolation required')
        if self.guidance_quarantine.get('core_loss'):
            if not self.guidance_quarantine.get('cold_initializing') or not self.guidance_quarantine.get('cold_boot',{}).get('passed'):raise ValueError('Cold-core loss prevents sensor recovery')
        if not self.flight_services.power_available:raise ValueError('Guidance supply must be restored before sensor recovery')
        if not self.flight_services.can_sustain_guidance(dt):raise ValueError('Guidance supply cannot sustain sensor recovery')
        if self.ags_atca is None or self.ags_atca.config['failed']:raise ValueError('Healthy manual-rate ATCA required')
        from guidance_hardware_contacts import healthy
        if not healthy(self.ags_atca.config):raise ValueError('ATCA contact faults require repair before recovery')
        if type(crew_channel32) is not int or not 0<=crew_channel32<=0o77777 or crew_channel32&255!=255:raise ValueError('Crew jet isolation must be cleared before recovery')
        if self.rcs is None or not self.rcs.enabled or not self.rcs.fuel>0:raise ValueError('Available fueled RCS required before recovery')
        candidate=copy.deepcopy(self)
        candidate.ags_atca.config['mode_control']='attitude_hold'
        if candidate.ags_atca.mode!='attitude_hold':raise ValueError('Manual-rate mode contact unavailable')
        candidate.ags_atca.set_power(True,candidate.elapsed)
        inputs=dict(channel30=0o77777,channel11=0,channel5=0,channel6=0,channel32=crew_channel32,input31=0o37777,ags_ports=[0o777777]*17)
        if candidate.guidance_quarantine.get('attached_outage'):
            from guidance_attached_outage import contacts
            physical=contacts(crew_contacts)
            if physical['channel32']!=crew_channel32 or physical['input31']!=0o37777:raise ValueError('Matching available jets and centered manual RHC required')
            if not physical['channel30']&0o1000 or physical['channel30']&0o14!=0o14:raise ValueError('AGS selection, released ABORT STAGE and disarmed main engine required for recovery')
            inputs.update(physical);inputs['channel30']|=4
            candidate.guidance_quarantine['last_crew_contacts']=physical
            inputs['throttle']=dict(zip(('positive','negative','zero'),candidate.descent_engine.baseline or (0,0,0)))
            inputs['channel12']=0
            signals=candidate._step_with_staging(dt,0o777777,inputs)
        else:
            if crew_contacts is not None:raise ValueError('Crew override requires explicit attached-outage mode')
            signals=candidate._step_without_staging(dt,0o777777,inputs)
        if not candidate.flight_services.guidance_available or candidate.flight_services.power_interrupted:raise ValueError('Guidance supply lost during sensor recovery')
        candidate.guidance_quarantine['sensor_delivery']='reacquiring'
        candidate.guidance_quarantine['manual_rate_control']=True
        self.__dict__.update(candidate.__dict__)
        return signals

    def reconnect_guidance(self,proof):
        from guidance_recovery_gate import assess
        acceptance=assess(self,proof)
        if not acceptance['passed']:raise ValueError('Guidance reconnection rejected: '+str(acceptance['failures']))
        candidate=copy.deepcopy(self)
        history=getattr(candidate,'guidance_recovery_history',[])
        history.append(dict(seconds=candidate.elapsed,isolation=copy.deepcopy(candidate.guidance_quarantine),acceptance=acceptance))
        candidate.guidance_recovery_history=history
        del candidate.guidance_quarantine
        self.__dict__.clear();self.__dict__.update(candidate.__dict__)
        return acceptance

    def atca_power(self,powered):
        """Switch only estimated ATCA electronics, not the guidance-computer supply."""
        if self.ags_atca is None:raise ValueError('Configure ATCA before changing its supply')
        candidate=copy.deepcopy(self)
        candidate.ags_atca.set_power(powered,candidate.elapsed)
        self.__dict__.update(candidate.__dict__)

    def ces_power(self,powered):
        """Apply the estimated CES relay supply at the current plant boundary."""
        if self.ces_sequence is None:raise ValueError('Configure CES before changing its supply')
        candidate=copy.deepcopy(self)
        candidate.ces_sequence.set_power(powered,candidate.elapsed)
        self.__dict__.update(candidate.__dict__)

    def staging_command(self,master_arm,stage_fire,ces_fire,abort_stage):
        if self.staging_sequence is None:raise ValueError('Configure EDS staging before applying contacts')
        if self.flight_services and (stage_fire or ces_fire) and not self.flight_services.stage_ready:raise ValueError('Transfer to ascent power before applying a fire contact')
        candidate=copy.deepcopy(self)
        candidate.staging_sequence.command(master_arm,stage_fire,ces_fire,abort_stage)
        if candidate.staging_sequence.deadfaced and candidate.flight_services:candidate.flight_services.disconnect_descent(candidate.elapsed)
        if candidate.staging_sequence.deadfaced and candidate.stage and candidate.stage.config.get('carries_landing_radar',False):
            candidate.radar.landing_powered=False
        self.__dict__.update(candidate.__dict__)

    def _update_ces(self,lm_state,ags_discretes):
        if not self.ces_sequence or self.staging_sequence.released:return
        if not isinstance(lm_state,dict):raise ValueError('CES requires current LM telemetry')
        quiet=not self.engine and self.descent_engine.force==0 and self.descent_engine.level==0
        if self.flight_services:quiet=quiet and self.flight_services.stage_ready
        fire=self.ces_sequence.update(self.elapsed,lm_state.get('channel30'),quiet,
            not bool(ags_discretes&0o2000) and bool(ags_discretes&0o1000) and
            (self.ags_atca is None or self.ags_atca.mode=='auto'))
        if self.ces_sequence.abort_latched:
            if self.flight_services:self.flight_services.command(self.elapsed)
            self.staging_sequence.command(False,False,fire,True)
            if self.staging_sequence.deadfaced:
                if self.flight_services:self.flight_services.disconnect_descent(self.elapsed)
                if self.stage.config.get('carries_landing_radar',False):self.radar.landing_powered=False

    def step(self,dt,ags_discretes,lm_state=None):
        if getattr(self,'guidance_quarantine',None) is not None:raise ValueError('Guidance requalification required before reconnecting controls')
        return self._step_with_staging(dt,ags_discretes,lm_state)

    def _step_with_staging(self,dt,ags_discretes,lm_state=None):
        if self.staging_sequence is None:
            if not isinstance(self.gravity,EphemerisGravity):return self._step_without_staging(dt,ags_discretes,lm_state)
            candidate=copy.deepcopy(self)
            result=candidate._step_without_staging(dt,ags_discretes,lm_state)
            self.__dict__.update(candidate.__dict__)
            return result
        if type(dt) not in (int,float) or not math.isfinite(dt) or not 0<dt<=.020000001:
            raise ValueError('Environment slice must be at most 20 ms')
        candidate=copy.deepcopy(self);end=self.elapsed+dt;totals=None
        while candidate.elapsed<end:
            candidate._update_ces(lm_state,ags_discretes)
            due=candidate.staging_sequence.next_event()
            boundary=min(end,due) if due is not None else end
            ces_due=candidate.ces_sequence.next_event(candidate.elapsed) if candidate.ces_sequence else None
            if ces_due is not None:boundary=min(boundary,ces_due)
            service_due=candidate.flight_services.next_event() if candidate.flight_services else None
            if service_due is not None:boundary=min(boundary,service_due)
            if boundary<candidate.elapsed:raise ValueError('EDS and vehicle clocks diverged')
            if boundary>candidate.elapsed:
                signals=candidate._step_without_staging(boundary-candidate.elapsed,ags_discretes,lm_state)
                if totals is None:totals=signals
                else:
                    for key in ('pipa','asa','asa_gyro'):
                        if key in signals:totals[key]=[a+b for a,b in zip(totals[key],signals[key])]
                    totals['engine_on']=signals['engine_on']
            cut=candidate.staging_sequence.advance(boundary)
            if cut and not candidate.staging_sequence.released:
                candidate._separate()
                candidate.staging_sequence.released=True
                candidate.stage_events[-1]['command_source']='EDS crew/CES contacts'
        candidate._update_ces(lm_state,ags_discretes)
        self.__dict__.update(candidate.__dict__)
        return totals

    def _step_without_staging(self,dt,ags_discretes,lm_state=None):
        if type(dt) not in (int,float) or not math.isfinite(dt) or not 0<dt<=.020000001:raise ValueError('Environment slice must be at most 20 ms')
        if type(ags_discretes) is not int or not 0<=ags_discretes<=0o777777:raise ValueError('Invalid AGS discrete word')
        on=not bool(ags_discretes&0o2000);off=not bool(ags_discretes&0o1000)
        selected=False;engine_armed=True
        if self.rcs or self.engine_control in ('pgns','selected'):
            fields=('channel30','channel11')+(('channel5','channel6') if self.rcs else ())
            if self.rcs and self.rcs.requires_crew_contacts:fields+=('channel32',)
            if not isinstance(lm_state,dict) or any(type(lm_state.get(k)) is not int or not 0<=lm_state[k]<=0o77777 for k in fields):raise ValueError('Updated LM output telemetry required for propulsion')
            selected=not bool(lm_state['channel30']&0o1000)
        if self.engine_control=='pgns' or self.engine_control=='selected' and selected:
            on=bool(lm_state['channel11']&0o10000);off=bool(lm_state['channel11']&0o20000)
            engine_armed=selected and not bool(lm_state['channel30']&4)
        elif self.engine_control=='selected':engine_armed=not bool(lm_state['channel30']&4)
        # AOH 2.1.3.4: AGS guidance steering and engine control require AUTO.
        # Preserve the original computer output and retained RCS attitude hold.
        ags_engine_enabled=(self.ags_atca is None or selected or
                            self.ags_atca.mode=='auto')
        engine_armed=engine_armed and ags_engine_enabled
        if self.descent_engine and not self.propulsion_detached and self.armed and engine_armed and on and not off:
            if self.engine_control=='selected' and not selected and not lm_state['channel30']&0o20:
                raise ValueError('AGS DPS control requires explicit manual throttle selection')
            if lm_state['channel30']&0o20 and 'manual_throttle_fraction' not in self.descent_engine.config:
                raise ValueError('Manual DPS throttle is not modeled; assert auto-throttle contact before firing')
        self.conflicting_commands=on and off
        deadfaced=bool(self.staging_sequence and self.staging_sequence.deadfaced and self.stage_owns_descent)
        propulsion_state=lm_state
        if deadfaced:
            # Isolate only descent-stage command wiring; preserve retained RCS,
            # ascent-engine and navigation contacts. Keep the shutdown tail.
            propulsion_state=copy.deepcopy(lm_state)
            baseline=self.descent_engine.baseline or (0,0,0)
            propulsion_state['throttle']=dict(zip(('positive','negative','zero'),baseline))
            propulsion_state['channel30']=propulsion_state.get('channel30',0)|0o1000
        main_direction=self.descent_gimbal.step(dt,propulsion_state) if self.descent_gimbal and not self.propulsion_detached else self.main_direction[:]
        engine_fuel=self.stage.fuel if self.stage_owns_descent else self.fuel
        self.engine=not self.propulsion_detached and not deadfaced and not (self.ces_sequence and self.ces_sequence.abort_latched) and self.armed and engine_armed and on and not off and engine_fuel>0
        flow=THRUST/(ISP*G0) if self.engine else 0.
        burned=min(self.fuel,flow*dt)
        # Average force handles a final partial fuel interval without negative fuel.
        force=burned*ISP*G0/dt
        if self.descent_engine and not self.propulsion_detached:
            force,burned=self.descent_engine.step(dt,propulsion_state,self.engine,engine_fuel)
            # Shutdown response continues consuming fuel and blocks staging.
            self.engine=force>0
        if self.ascent_engine:
            ascent_force,ascent_burned=self.ascent_engine.step(dt,ags_discretes,lm_state,self.armed and ags_engine_enabled and (not self.flight_services or self.flight_services.aps_ready),self.fuel,self.propulsion_detached)
            if self.propulsion_detached:
                force,burned=ascent_force,ascent_burned
                self.engine=force>0
                self.conflicting_commands=self.ascent_engine.conflicting
        rcs_fuel=self.rcs.fuel if self.rcs else 0.
        if self.descent_gimbal and not self.propulsion_detached:main_direction=self.descent_gimbal.apply_thrust(force)
        main_force=[force*x for x in main_direction]
        words=[lm_state.get('channel5',0),lm_state.get('channel6',0)] if lm_state else [0,0]
        if self.ags_atca:
            backup=self.ags_atca.commands(self.elapsed,lm_state.get('ags_ports'),self.rate,self.rcs.jets,not selected,lm_state.get('channel32',0o77777),lm_state.get('input31'))
            if not selected:words=backup
        rcs=self.rcs.step(dt,*words,selected or bool(self.ags_atca and self.ags_atca.config['powered'] and not self.ags_atca.config['failed']),lm_state.get('channel32')) if self.rcs else dict(force_body_n=[0.,0.,0.],torque_body_nm=[0.,0.,0.],burned_kg=0.)
        end_geometry=None
        if self.mass_geometry:
            stage_burn=self.stage_owns_descent and not self.propulsion_detached
            def properties(fraction):
                return self.mass_properties.state(self.fuel-(0 if stage_burn else fraction*burned),rcs_fuel-fraction*rcs['burned_kg'],(self.stage.fuel-fraction*burned if stage_burn else self.stage.fuel) if self.stage else 0,bool(self.attached))
            midpoint_geometry=properties(.5);end_geometry=properties(1.)
            delta=self._move_mass_center(midpoint_geometry)
            correction=cross(delta,rcs['force_body_n'])
            rcs['torque_body_nm']=[a-b for a,b in zip(rcs['torque_body_nm'],correction)]
            if self.rcs:self.rcs.last_torque=rcs['torque_body_nm'][:]
        mass=self.dry+self.attached+self.fuel+rcs_fuel-(burned+rcs['burned_kg'])/2
        contact=self.landing_gear.forces(self.position,self.velocity,self.attitude,self.rate,self.radius,dt,mass,self.terrain,self.elapsed) if self.landing_gear else dict(force_body_n=[0.,0.,0.],torque_body_nm=[0.,0.,0.])
        rotation_dt=max(0.,min(dt,self.elapsed+dt-self.rate_start))
        midpoint_dt=max(0.,min(dt/2,self.elapsed+dt/2-self.rate_start))
        rotation=None
        if self.rigid:
            torque=[a+b+c+d+e for a,b,c,d,e in zip(self.external_torque,cross(self.thrust_lever,main_force),rcs['torque_body_nm'],contact['torque_body_nm'],self.external_wrench['torque_body_nm'])]
            if self.gravity.torques:
                sample_position=[p+v*dt/2 for p,v in zip(self.position,self.velocity)]
                gravity_torque=gravity_at(self.gravity,self.elapsed+dt/2).torque(sample_position,advance(self.attitude,self.rate,dt/2),self.rigid.inertia)
                torque=[a+b for a,b in zip(torque,gravity_torque)]
            rotation=copy.deepcopy(self.rigid);half=copy.deepcopy(self.rigid)
            if self.mass_properties and not self.mass_geometry:
                stage_burn=self.stage_owns_descent and not self.propulsion_detached
                end=self.mass_properties.assembly(self.fuel-(0 if stage_burn else burned),self.rcs.fuel if self.rcs else 0,(self.stage.fuel-burned if stage_burn else self.stage.fuel) if self.stage else 0,not self.separated and bool(self.attached))
                mid=[[(a+b)/2 for a,b in zip(row,last)] for row,last in zip(self.rigid.inertia,end)]
                half.step_mass_flow(dt/2,torque,mid);rotation.step_mass_flow(dt,torque,end)
            else:
                half.step(dt/2,torque);rotation.step(dt,torque)
            midpoint=half.attitude
        else:midpoint=advance(self.attitude,self.rate,midpoint_dt)
        body_force=[(rcs['force_body_n'][i]+main_force[i]+contact['force_body_n'][i])/mass for i in range(3)]
        external_body=rotate(inverse(midpoint),self.external_wrench['force_inertial_n'])
        body_force=[a+b/mass for a,b in zip(body_force,external_body)]
        specific=rotate(midpoint,body_force)
        gravity=gravity_at(self.gravity,self.elapsed+dt/2).acceleration
        g=gravity_at(self.gravity,self.elapsed).acceleration(self.position);a=[g[i]+specific[i] for i in range(3)]
        # Accelerometers measure local non-gravitational acceleration. The
        # rotating rigid mount adds tangential/centripetal terms; subtract the
        # local gravity rather than treating gravity as an accelerometer input.
        midpoint_position=[self.position[i]+self.velocity[i]*dt/2+a[i]*dt*dt/8 for i in range(3)]
        midpoint_gravity=gravity(midpoint_position)
        omega=half.rate if rotation else self.rate
        alpha=half.acceleration(omega,torque) if rotation else [0.,0.,0.]
        def instrument_force(name):
            offset=self.instrument_offsets[name]
            if not any(offset):return specific[:]
            displacement=rotate(midpoint,offset)
            sensor_position=[x+y for x,y in zip(midpoint_position,displacement)]
            if self.terrain:
                if self.terrain.contact(sensor_position,self.elapsed+dt/2)['clearance_m']<=0:raise ValueError('Instrument intersects terrain')
            elif math.hypot(*sensor_position)<=self.radius:raise ValueError('Instrument intersects reference surface')
            rotational=rotate(midpoint,[x+y for x,y in zip(cross(alpha,offset),cross(omega,cross(omega,offset)))])
            sensor_gravity=gravity(sensor_position)
            return [specific[i]+rotational[i]+midpoint_gravity[i]-sensor_gravity[i] for i in range(3)]
        sensor_stable=self.stable
        if self.imu_coarse_servo is not None:
            sensor_stable=copy.deepcopy(self.imu_coarse_servo).step(dt/2,midpoint,self.stable)
        if self.imu_fine_torquer is not None and self.imu_fine_torquer.response is not None:
            sensor_stable=copy.deepcopy(self.imu_fine_torquer).step(sensor_stable,dt/2)
        pipa_force=self.pipa_cal.measure(rotate(inverse(sensor_stable),instrument_force('pipa')))
        asa_force=self.asa_cal.measure(rotate(inverse(midpoint),instrument_force('asa')) if any(self.instrument_offsets['asa']) else body_force)
        gyro_rates=None
        if self.asa_gyro_cal:
            # Prescribed rotation may start partway through this interval.
            sensed_rate=omega if rotation else [x*rotation_dt/dt for x in self.rate]
            gyro_rates=self.asa_gyro_cal.measure(sensed_rate)
            if any(abs(x)>32000*2**-16 for x in gyro_rates):
                raise ValueError('ASA gyro pulse frequency outside 0..64000 Hz')
        position=[self.position[i]+self.velocity[i]*dt+.5*a[i]*dt*dt for i in range(3)]
        if self.terrain:
            if self.terrain.contact(position,self.elapsed+dt)['clearance_m']<=0:raise ValueError('Vehicle COM intersects terrain; structural impact is not modeled')
        elif math.sqrt(sum(x*x for x in position))<=self.radius:raise ValueError('Surface intersection: contact dynamics are not modeled')
        g2=gravity_at(self.gravity,self.elapsed+dt).acceleration(position)
        if self.released_body:self.released_body.step(dt)
        self.velocity=[self.velocity[i]+.5*(a[i]+g2[i]+specific[i])*dt for i in range(3)]
        self.position=position
        if self.stage_owns_descent and not self.propulsion_detached:
            self.stage.consume(burned);self.attached=self.stage.mass
        else:self.fuel-=burned
        if self.flight_services:
            self.flight_services.advance(self.elapsed+dt,ascent_burned if self.ascent_engine else 0.)
            if (not self.flight_services.guidance_available or self.flight_services.power_interrupted) and getattr(self,'guidance_quarantine',None) is None:raise ValueError('Guidance power unavailable; physical execution must stop')
        self.elapsed+=dt;self.steps+=1
        if rotation:self.rigid=rotation;self.attitude=rotation.attitude[:];self.rate=rotation.rate[:]
        else:self.attitude=advance(self.attitude,self.rate,rotation_dt)
        if self.imu_coarse_servo is not None:
            self.stable=self.imu_coarse_servo.step(dt,self.attitude,self.stable)
        if self.imu_fine_torquer is not None and self.imu_fine_torquer.response is not None:
            self.stable=self.imu_fine_torquer.step(self.stable,dt)
        if end_geometry is not None:self._move_mass_center(end_geometry)
        signals={'pipa':[self.pipa[i].integrate(pipa_force[i]*dt+self.pending_pipa_dv[i],dt) for i in range(3)],
                'asa':[self.asa[i].integrate(asa_force[i]*dt+self.pending_asa_dv[i],dt) for i in range(3)],'engine_on':self.engine}
        if gyro_rates is not None:
            signals['asa_gyro']=[self.asa_gyro[i].integrate(gyro_rates[i]*dt,dt) for i in range(3)]
        self.pending_pipa_dv=[0.,0.,0.];self.pending_asa_dv=[0.,0.,0.]
        return signals

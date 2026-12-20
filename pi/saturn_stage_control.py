"""Single-stage Saturn control rig: ladder -> FCC -> gimbals -> body -> rates.

Every gain, sign, engine location and inertia is explicit. This provides the
rotating control component, not a complete staged Saturn flight model. It has
fixed inertia, imposed engine thrust, ideal measured rates plus a supplied
calibration matrix/bias, and no aerodynamics or flexible structure.
"""
import copy
import math
from lvda_attitude_commands import AttitudeCommands
from reference_frames import vector,quaternion,rotate,multiply
from rigid_body import RigidBody,cross,mv,physical_inertia
from saturn_fcc import FlightControlComputer,RateLimitedActuator,duration,scalar


def engine_wrench(location,orientation,pitch,yaw,thrust):
    """Engine frame +X is thrust; pitch about +Y then yaw about +Z.

    Mount quaternion maps engine coordinates into body coordinates. A gimbal
    joint is at the supplied location relative to the fixed vehicle COM.
    """
    location=vector(location,3,'Engine location');orientation=quaternion(orientation)
    pitch=scalar(pitch,'pitch deflection');yaw=scalar(yaw,'yaw deflection');thrust=scalar(thrust,'engine thrust')
    if thrust<0 or max(abs(pitch),abs(yaw))>=math.pi/2:raise ValueError('Invalid thrust or gimbal envelope')
    # Rz(yaw) Ry(pitch) [T,0,0], transformed by the fixed engine mount.
    force=rotate(orientation,[thrust*math.cos(yaw)*math.cos(pitch),
                              thrust*math.sin(yaw)*math.cos(pitch),-thrust*math.sin(pitch)])
    return force,cross(location,force)


class SaturnStageControl:
    def __init__(self,configuration,selector_banks=None):
        keys={'inertia_kg_m2','body_to_inertial','body_rate_rad_s','fcc','engines','rate_matrix','rate_bias_rad_s','provenance'}
        if not isinstance(configuration,dict) or set(configuration)!=keys:raise ValueError('Complete rotating-stage configuration required')
        if not isinstance(configuration['provenance'],str) or not configuration['provenance'].strip():raise ValueError('Stage geometry provenance required')
        self.configuration=copy.deepcopy(configuration)
        self.body=RigidBody(physical_inertia(configuration['inertia_kg_m2']),configuration['body_to_inertial'],configuration['body_rate_rad_s'])
        self.fcc=FlightControlComputer(configuration['fcc']);self.ladder=AttitudeCommands()
        from saturn_fcc_selectors import FccSelectors
        self.selectors=FccSelectors(self.fcc,selector_banks) if selector_banks is not None else None
        matrix=configuration['rate_matrix']
        if not isinstance(matrix,list) or len(matrix)!=3:raise ValueError('Explicit gyro projection/calibration required')
        self.rate_matrix=[vector(row,3,'Gyro matrix') for row in matrix];self.rate_bias=vector(configuration['rate_bias_rad_s'],3,'Gyro bias')
        self.engines=[];self.seconds=0.;self.last_force=[0.,0.,0.];self.last_torque=[0.,0.,0.];self.fault=None
        if not isinstance(configuration['engines'],list) or not 1<=len(configuration['engines'])<=5:raise ValueError('One to five explicit engine mounts required')
        for engine in configuration['engines']:
            if not isinstance(engine,dict) or set(engine)!={'location_body_m','engine_to_body','allocation','pitch_actuator','yaw_actuator'}:raise ValueError('Engine geometry, allocation and actuator parameters required')
            allocation=engine['allocation']
            if not isinstance(allocation,list) or len(allocation)!=2:raise ValueError('Two explicit three-axis allocation rows required')
            self.engines.append(dict(location=vector(engine['location_body_m'],3,'Engine location'),orientation=quaternion(engine['engine_to_body']),
                allocation=[vector(row,3,'Actuator allocation') for row in allocation],
                pitch=RateLimitedActuator(engine['pitch_actuator']),yaw=RateLimitedActuator(engine['yaw_actuator'])))

    def consume(self,frame):
        if self.fault:raise ValueError('Stage control fault: '+self.fault)
        # Caller splits integration at every output frame before applying it.
        if not isinstance(frame,dict) or type(frame.get('cycle')) is not int or abs(frame['cycle']*168/2048000-self.seconds)>1e-8:
            raise ValueError('Advance rotating control to the exact output cycle')
        try:return self.ladder.consume(frame)
        except ValueError as error:
            self.fault=str(error)
            raise

    def consume_selector(self,event):
        if self.fault:raise ValueError('Stage control fault: '+self.fault)
        if self.selectors is None:raise ValueError('Explicit FCC selector banks required')
        try:return self.selectors.consume(event,self.seconds)
        except ValueError as error:
            self.fault=str(error);raise

    def step(self,dt,engine_thrust_n):
        if self.fault:raise ValueError('Stage control fault: '+self.fault)
        dt=duration(dt);thrust=vector(engine_thrust_n,len(self.engines),'Per-engine thrust')
        if min(thrust)<0:raise ValueError('Nonnegative engine thrust required')
        channels=self.ladder.channels
        if max(thrust)>0 and not all(channels[a]['received'] for a in self.fcc.axes):raise ValueError('All three ladder axes must be initialized before powered control integration')
        candidate=copy.deepcopy(self)
        try:
            rates=[x+b for x,b in zip(mv(candidate.rate_matrix,candidate.body.rate),candidate.rate_bias)]
            output=candidate.fcc.step(dt,[channels[a]['radians'] if channels[a]['received'] else 0. for a in candidate.fcc.axes],rates)
            force=[0.,0.,0.];torque=[0.,0.,0.]
            for engine,thrust_n in zip(candidate.engines,thrust):
                commands=mv(engine['allocation'],output)
                pitch=engine['pitch'].step(dt,commands[0]);yaw=engine['yaw'].step(dt,commands[1])
                f,t=engine_wrench(engine['location'],engine['orientation'],pitch,yaw,thrust_n)
                force=[a+b for a,b in zip(force,f)];torque=[a+b for a,b in zip(torque,t)]
            vector(force,3,'Total thrust');vector(torque,3,'Total torque')
            candidate.body.step(dt,torque);candidate.seconds+=dt
            candidate.last_force=force;candidate.last_torque=torque
        except (ValueError,OverflowError) as error:
            self.fault=str(error);raise ValueError(self.fault) from error
        self.__dict__.update(candidate.__dict__)
        return self.snapshot()

    def snapshot(self):
        return dict(seconds=self.seconds,body=self.body.snapshot(),fcc=self.fcc.snapshot(),ladder=self.ladder.snapshot(),
                    actuators_rad=[[e['pitch'].angle,e['yaw'].angle] for e in self.engines],force_body_n=self.last_force[:],
                    torque_body_nm=self.last_torque[:],force_inertial_n=rotate(self.body.attitude,self.last_force),
                    configuration=copy.deepcopy(self.configuration),fault=self.fault,
                    selectors=self.selectors.snapshot() if self.selectors else None,
                    full_staged_vehicle_modeled=False,as512_calibration_verified=False)

"""Configured CM/SM RCS rigid vehicle driven by timed AGC channel 5/6 words.

Artemis JET_SELECTION_LOGIC writes these output channels. Jet wiring, geometry,
parameters and control ownership are explicit inputs, not inferred flight data.
Optional SPS consumes channel 11 bit 13 with optional incremental TVC and IMU
feedback. CM/SM separation, entry and docking require separate components.
"""
import copy
import math
from gravity_field import GravityField
from ephemeris_gravity import EphemerisGravity,at as gravity_at
from rcs_actuators import RcsActuators
from sps_engine import SpsEngine
from cm_entry_environment import CmEntryEnvironment,pressure
from cm_earth_landing import EarthLanding
from csm_navigation import CsmNavigation
from reference_frames import vector,rotate
from rigid_body import RigidBody,physical_inertia,tensor,mv

class _SurfaceCrossing(ValueError):
    pass


class CsmRcsVehicle:
    def __init__(self,config):
        keys={'dry_mass_kg','dry_inertia_kg_m2','fuel_inertia_per_kg_m2','position_m','velocity_m_s',
              'body_to_inertial','body_rate_rad_s','rcs','mu_m3_s2','radius_m','gravity',
              'computer_control_enabled','provenance'}
        if not isinstance(config,dict) or set(config)-{'sps','navigation','entry_environment','earth_landing','third_body_ephemeris','source_mass_fit','approach_midcourse_lead_s'}!=keys:raise ValueError('Complete CM/SM RCS vehicle definition required')
        lead=config.get('approach_midcourse_lead_s',1200.)
        if type(lead) not in (int,float) or not math.isfinite(lead) or not 1200<=lead<=1800:
            raise ValueError('Midcourse lead must preserve the 900 s alignment reserve')
        m=config['dry_mass_kg']
        if type(m) not in (int,float) or not math.isfinite(m) or m<=0:raise ValueError('Positive dry mass required')
        if type(config['computer_control_enabled']) is not bool:raise ValueError('Explicit computer control ownership required')
        if not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('Vehicle parameter provenance required')
        physical_inertia(config['dry_inertia_kg_m2']);tensor(config['dry_inertia_kg_m2'])
        physical_inertia(config['fuel_inertia_per_kg_m2'],allow_zero=True)
        self.config=copy.deepcopy(config);self.dry=m;self.rcs=RcsActuators(config['rcs'])
        if self.rcs.requires_crew_contacts:raise ValueError('LM crew-contact wiring cannot be inferred for CM/SM')
        self.sps=SpsEngine(config['sps']) if 'sps' in config else None
        self.entry_environment=CmEntryEnvironment(config['entry_environment']) if 'entry_environment' in config else None
        self.earth_landing=EarthLanding(config['earth_landing']) if 'earth_landing' in config else None
        self.released_landing_inventory=[]
        if self.earth_landing and (not self.entry_environment or self.sps):raise ValueError('Earth landing requires separated CM with atmosphere')
        self.navigation=CsmNavigation(config['navigation']) if 'navigation' in config else None
        if 'source_mass_fit' in config:
            from csm_source_mass_fit import EMPTY_MASS
            if config['source_mass_fit']!='artemis_csm_nominal' or self.sps is None or self.entry_environment is not None or abs(m+self.rcs.fuel-EMPTY_MASS)>1e-8:
                raise ValueError('Source mass fit requires intact nominal SPS-empty CSM inventory')
        self.body=RigidBody(self.inertia(self.rcs.fuel),config['body_to_inertial'],config['body_rate_rad_s'])
        self.gravity=GravityField(config['mu_m3_s2'],config['radius_m'],config['gravity'])
        if 'third_body_ephemeris' in config:self.gravity=EphemerisGravity(config['mu_m3_s2'],config['radius_m'],config['gravity'],config['third_body_ephemeris'])
        self.position=vector(config['position_m'],3,'CM/SM position');self.velocity=vector(config['velocity_m_s'],3,'CM/SM velocity')
        self._above(self.position)
        self.seconds=0.;self.sequence=0;self.last_cycle=-1;self.words={5:0,6:0};self.fault=None
        self.last_specific=[0.,0.,0.]
        self.external_wrench=None
        if self.sps:self.words[0o11]=0

    def inertia(self,fuel):
        if 'source_mass_fit' in self.config:
            from csm_source_mass_fit import tensor as source_tensor
            return source_tensor(self.sps.mass,fuel,self.config['rcs']['fuel_kg'])
        return [[self.config['dry_inertia_kg_m2'][i][j]+fuel*self.config['fuel_inertia_per_kg_m2'][i][j]+(self.sps.mass*self.sps.config['inertia_per_kg_m2'][i][j] if self.sps else 0.) for j in range(3)] for i in range(3)]

    def set_external_wrench(self,force_inertial_n,torque_body_nm):
        self.external_wrench=dict(force_inertial_n=vector(force_inertial_n,3,'External force'),
                                  torque_body_nm=vector(torque_body_nm,3,'External torque'))

    def _above(self,p):
        if math.hypot(*p)<=self.gravity.radius:raise _SurfaceCrossing('CM/SM surface crossing requires a contact/entry model')

    def _transaction_copy(self):
        # Only immutable parameter objects are shared. Tanks, valve levels,
        # counters, servo errors and all state lists remain private to rollback.
        memo={id(self.config):self.config,id(self.gravity):self.gravity}
        for jet in self.rcs.jets:
            for key in ('direction_body','location_body_m','secondary_force_body_n','secondary_torque_body_nm'):
                memo[id(jet[key])]=jet[key]
        for component in (self.navigation,self.sps):
            if component is not None:memo[id(component.config)]=component.config
        if self.navigation and self.navigation.coarse:
            memo[id(self.navigation.coarse.config)]=self.navigation.coarse.config
        if self.sps and self.sps.tvc:memo[id(self.sps.tvc.config)]=self.sps.tvc.config
        return copy.deepcopy(self,memo)

    PHYSICAL_OUTPUTS = frozenset((5,6,0o11,0o12,0o171,0o172,0o174,0o175,0o176,0o177))

    def consume(self,frame,hz):
        if self.fault:raise ValueError(self.fault)
        try:
            if type(hz) not in (int,float) or not math.isfinite(hz) or hz<=0:raise ValueError('Positive clock frequency required')
            if not isinstance(frame,dict) or any(type(frame.get(k)) is not int for k in ('sequence','cycle','address','value')):raise ValueError('Integer complete output frame required')
            if frame['sequence']!=self.sequence+1 or frame['cycle']<max(0,self.last_cycle):raise ValueError('Missing or reversed CM output frame')
            if not 0<=frame['address']<=0o777 or not 0<=frame['value']<=0o77777:raise ValueError('Invalid AGC output word')
            if frame['address'] in self.PHYSICAL_OUTPUTS:
                if abs(frame['cycle']/hz-self.seconds)>1e-9:raise ValueError('Advance vehicle to exact output cycle')
            elif frame['cycle']/hz < self.seconds-1e-9:
                raise ValueError('Output precedes vehicle time')
            if self.navigation:self.navigation.consume(frame['address'],frame['value'])
            if self.sps and self.sps.tvc:self.sps.tvc.consume(frame['address'],frame['value'])
            if frame['address'] in self.words:self.words[frame['address']]=frame['value']
            self.sequence=frame['sequence'];self.last_cycle=frame['cycle']
        except ValueError as error:self.fault=str(error);raise

    def step(self,dt):
        if self.fault:raise ValueError(self.fault)
        if type(dt) not in (int,float) or not math.isfinite(dt) or not 0<dt<=.020000001:raise ValueError('Positive slice of at most 20 ms required')
        candidate=self._transaction_copy()
        try:candidate._step(dt)
        except (ValueError,OverflowError) as error:self.fault=str(error);raise ValueError(self.fault) from error
        self.__dict__.update(candidate.__dict__)

    def _step(self,dt):
        if not self.earth_landing:return self._free_step(dt)
        if self.earth_landing.impact is not None:
            # A terminal preimpact state, not a fabricated floating trajectory.
            self.seconds+=dt
            return
        prior=self._transaction_copy()
        try:self._free_step(dt)
        except _SurfaceCrossing:
            low=0.;high=dt;best=prior
            for _ in range(32):
                middle=(low+high)/2;trial=prior._transaction_copy()
                try:trial._free_step(middle)
                except _SurfaceCrossing:high=middle
                else:low=middle;best=trial
            self.__dict__.update(best.__dict__)
            r=math.hypot(*self.position)
            self.position=[x*self.gravity.radius/r for x in self.position]
            self.earth_landing.contact(self.seconds,self.position,self.velocity,self.body.attitude,
                                       self.body.rate,self.entry_environment.config['rotation_rad_s'],self.dry+self.rcs.fuel)
            self.seconds=prior.seconds+dt

    def _free_step(self,dt):
        if self.earth_landing:
            released=self.earth_landing.advance(self.seconds,math.hypot(*self.position)-self.gravity.radius,
                                                 sum(x*v for x,v in zip(self.position,self.velocity))<0.,
                ambient_pressure_pa=pressure(math.hypot(*self.position)-self.gravity.radius,self.entry_environment.config['upper_scale_height_m'])*self.entry_environment.config['density_multiplier'] if self.earth_landing.barostat is not None else None)
            if released:
                if released>=self.dry:raise ValueError('Landing release exceeds dry inventory')
                removed=[[x*released/self.dry for x in row] for row in self.config['dry_inertia_kg_m2']]
                self.released_landing_inventory.append(dict(seconds=self.seconds,mass_kg=released,
                    position_m=self.position[:],velocity_m_s=self.velocity[:],body_to_inertial=self.body.attitude[:],
                    body_rate_rad_s=self.body.rate[:],inertia_kg_m2=removed,
                    linear_momentum_kg_m_s=[released*x for x in self.velocity],
                    intrinsic_angular_momentum_inertial=rotate(self.body.attitude,mv(removed,self.body.rate)),
                    assumption='Lumped COM release, no impulse; detached aerodynamics not propagated'))
                self.config=copy.deepcopy(self.config)
                self.config['dry_inertia_kg_m2']=[[a-b for a,b in zip(row,r)] for row,r in zip(self.config['dry_inertia_kg_m2'],removed)]
                self.dry-=released;self.config['dry_mass_kg']=self.dry
                self.body=RigidBody(self.inertia(self.rcs.fuel),self.body.attitude,self.body.rate)
        before_rate=self.body.rate[:]
        mass=self.dry+self.rcs.fuel+(self.sps.mass if self.sps else 0.)
        result=self.rcs.step(dt,self.words[5],self.words[6],self.config['computer_control_enabled'] and not (self.earth_landing and self.earth_landing.rcs_inhibited))
        rcs_burned=result['burned_kg'];sps_before=self.sps.mass if self.sps else 0.
        removed=[[result['burned_kg']*v for v in row] for row in self.config['fuel_inertia_per_kg_m2']]
        if self.sps:
            sps=self.sps.step(dt,self.words[0o11],self.config['computer_control_enabled'])
            removed=[[removed[i][j]+sps['burned_kg']*self.sps.config['inertia_per_kg_m2'][i][j] for j in range(3)] for i in range(3)]
            result=dict(result,burned_kg=result['burned_kg']+sps['burned_kg'],force_body_n=[a+b for a,b in zip(result['force_body_n'],sps['force_body_n'])],torque_body_nm=[a+b for a,b in zip(result['torque_body_nm'],sps['torque_body_nm'])])
        end=self.inertia(self.rcs.fuel)
        if 'source_mass_fit' in self.config:
            # Integrate actual material flow across the break, avoiding
            # cancellation noise from subtracting near-equal large tensors.
            from csm_source_mass_fit import removed_material
            removed=removed_material(sps_before,sps['burned_kg'],rcs_burned)
        mid=[[(a+b)/2 for a,b in zip(row,last)] for row,last in zip(self.body.inertia,end)]
        half=copy.deepcopy(self.body)
        torque=result['torque_body_nm'][:]
        if self.external_wrench:torque=[a+b for a,b in zip(torque,self.external_wrench['torque_body_nm'])]
        aerodynamic=None
        if self.entry_environment:
            midpoint=[x+v*dt/2 for x,v in zip(self.position,self.velocity)]
            self._above(midpoint)
            aerodynamic=self.entry_environment.evaluate(midpoint,self.velocity,self.body.attitude,self.body.rate,self.gravity.radius)
            torque=[a+b for a,b in zip(torque,aerodynamic['torque_body_nm'])]
            if self.earth_landing:
                canopy=self.earth_landing.forces(aerodynamic['relative_velocity_m_s'],aerodynamic['density_kg_m3'],self.body.attitude,self.body.rate,self.body.inertia)
                aerodynamic['force_inertial_n']=[a+b for a,b in zip(aerodynamic['force_inertial_n'],canopy['force_inertial_n'])]
                torque=[a+b for a,b in zip(torque,canopy['torque_body_nm'])]
        if self.gravity.torques:
            g=gravity_at(self.gravity,self.seconds+dt/2).torque(self.position,self.body.attitude,self.body.inertia)
            torque=[a+b for a,b in zip(torque,g)]
        half.step_mass_flow(dt/2,torque,mid,removed_inertia=[[x/2 for x in row] for row in removed]);self.body.step_mass_flow(dt,torque,end,removed_inertia=removed)
        specific=rotate(half.attitude,[x/(mass-result['burned_kg']/2) for x in result['force_body_n']])
        if self.external_wrench:
            specific=[a+b/(mass-result['burned_kg']/2) for a,b in zip(specific,self.external_wrench['force_inertial_n'])]
        if aerodynamic:
            specific=[a+b/(mass-result['burned_kg']/2) for a,b in zip(specific,aerodynamic['force_inertial_n'])]
        if self.navigation:
            alpha=[(a-b)/dt for a,b in zip(self.body.rate,before_rate)]
            midpoint=[x+v*dt/2 for x,v in zip(self.position,self.velocity)]
            self.navigation.measure(dt,midpoint,half.attitude,half.rate,alpha,specific,gravity_at(self.gravity,self.seconds+dt/2))
        def derivative(y,seconds):
            self._above(y[:3]);g=gravity_at(self.gravity,seconds).acceleration(y[:3])
            return y[3:]+[a+b for a,b in zip(g,specific)]
        y=self.position+self.velocity
        a=derivative(y,self.seconds);b=derivative([x+dt*v/2 for x,v in zip(y,a)],self.seconds+dt/2)
        c=derivative([x+dt*v/2 for x,v in zip(y,b)],self.seconds+dt/2);d=derivative([x+dt*v for x,v in zip(y,c)],self.seconds+dt)
        z=vector([x+dt*(a[i]+2*b[i]+2*c[i]+d[i])/6 for i,x in enumerate(y)],6,'Integrated CM state')
        self._above(z[:3]);self.position=z[:3];self.velocity=z[3:];self.seconds+=dt;self.last_specific=specific
        if aerodynamic:self.entry_environment.record(aerodynamic,dt)

    def propagate(self,frames,end_cycle,hz):
        if self.fault:raise ValueError(self.fault)
        if type(hz) not in (int,float) or not math.isfinite(hz) or hz<=0 or type(end_cycle) is not int:
            raise ValueError('Integer end cycle and finite positive clock required')
        end=end_cycle/hz
        if not self.seconds<=end<=self.seconds+.0201:raise ValueError('One bounded output slice required')
        candidate=self._transaction_copy()
        try:
            for frame in frames:
                if not isinstance(frame,dict) or type(frame.get('cycle')) is not int:raise ValueError('Output cycle required')
                at=frame['cycle']/hz
                if not candidate.seconds<=at<=end:raise ValueError('Output outside vehicle slice')
                # CPU bank switches and display/downlink outputs still undergo
                # complete ledger validation, but do not partition plant physics.
                if frame.get('address') in self.PHYSICAL_OUTPUTS:
                    while at>candidate.seconds:candidate._step(min(.02,at-candidate.seconds))
                candidate.consume(frame,hz)
            while end>candidate.seconds:candidate._step(min(.02,end-candidate.seconds))
        except (ValueError,TypeError,OverflowError) as error:self.fault=str(error);raise ValueError(self.fault) from error
        self.__dict__.update(candidate.__dict__)

    def publish_radar(self,radar,boresight_inertial=None):
        if self.fault:raise ValueError(self.fault)
        radar.update_target(self.seconds,self.position,self.velocity,boresight_inertial)

    def snapshot(self):
        return dict(**({'external_wrench':copy.deepcopy(self.external_wrench)} if self.external_wrench else {}),**({'earth_landing':self.earth_landing.snapshot(),'released_landing_inventory':copy.deepcopy(self.released_landing_inventory)} if self.earth_landing else {}),**({'entry_environment':self.entry_environment.snapshot()} if self.entry_environment else {}),seconds=self.seconds,position_m=self.position[:],velocity_m_s=self.velocity[:],mass_kg=self.dry+self.rcs.fuel+(self.sps.mass if self.sps else 0.),
                    rigid_body=self.body.snapshot(),rcs=self.rcs.snapshot(),sps=self.sps.snapshot() if self.sps else None,sequence=self.sequence,words=dict(self.words),fault=self.fault,
                    specific_acceleration_inertial_m_s2=self.last_specific[:],configuration=copy.deepcopy(self.config),
                    navigation=self.navigation.snapshot() if self.navigation else None,flight_calibration_verified=False,complete_csm_modeled=False)

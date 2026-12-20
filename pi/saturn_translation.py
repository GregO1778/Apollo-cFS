"""Point-mass Saturn translation and released bodies; no flight calibration.

Positions and velocities use one inertial frame. Thrust and release impulse
vectors are supplied in that frame: this is not an attitude controller.
"""
import copy
import math
from gravity_field import GravityField
from reference_frames import vector
from saturn_propulsion import SaturnPropulsion, positive


class SaturnTranslation(SaturnPropulsion):
    def __init__(self, propulsion, configuration):
        if "ullage_jettison" in propulsion:
            raise ValueError("Ullage jettison requires the rigid SaturnFlight model")
        super().__init__(propulsion)
        keys = {'position_m', 'velocity_m_s', 'thrust_direction', 'mu_m3_s2',
                'radius_m', 'gravity', 'release_impulse_ns', 'provenance'}
        if not isinstance(configuration, dict) or set(configuration) != keys:
            raise ValueError('Complete translation configuration required')
        self.translation_configuration = copy.deepcopy(configuration)
        self.position = vector(configuration['position_m'], 3, 'Position')
        self.velocity = vector(configuration['velocity_m_s'], 3, 'Velocity')
        self.direction = vector(configuration['thrust_direction'], 3, 'Thrust direction')
        if abs(math.hypot(*self.direction)-1) > 1e-12:
            raise ValueError('Unit thrust direction required')
        if not isinstance(configuration['provenance'], str) or not configuration['provenance'].strip():
            raise ValueError('Explicit parameter provenance required')
        self.gravity = GravityField(configuration['mu_m3_s2'], configuration['radius_m'], configuration['gravity'])
        impulses = configuration['release_impulse_ns']
        if not isinstance(impulses, dict) or set(impulses) != {'SIC', 'SII', 'SII_AFT'}:
            raise ValueError('All release impulses required')
        self.release_impulses = {k: vector(v, 3, 'Release impulse') for k,v in impulses.items()}
        self.bodies = []
        self.release_records = []
        self._above_surface(self.position)

    def _above_surface(self, position):
        if math.hypot(*position) <= self.gravity.radius:
            raise ValueError('Surface crossing requires a contact/atmosphere model')

    def _integrate(self, position, velocity, dt, acceleration):
        def derivative(y):
            self._above_surface(y[:3])
            g = self.gravity.acceleration(y[:3])
            return y[3:] + [g[i]+acceleration[i] for i in range(3)]
        y = position + velocity
        a = derivative(y)
        b = derivative([y[i]+dt*a[i]/2 for i in range(6)])
        c = derivative([y[i]+dt*b[i]/2 for i in range(6)])
        d = derivative([y[i]+dt*c[i] for i in range(6)])
        z = [y[i]+dt*(a[i]+2*b[i]+2*c[i]+d[i])/6 for i in range(6)]
        vector(z, 6, 'Integrated state')
        self._above_surface(z[:3])
        return z[:3], z[3:]

    def advance(self, seconds):
        seconds = positive(seconds, 'time', zero=True)
        if self.fault:
            raise ValueError('Plant fault latched: '+self.fault)
        if seconds < self.seconds or seconds-self.seconds > .02000001:
            raise ValueError('Monotone plant slices of at most 20 ms required')
        pending = [s['separation_due'] for s in self.stages.values()
                   if s['attached'] and s['separation_due'] is not None]
        if self.interstage_due is not None:
            pending.append(self.interstage_due)
        inside = [t for t in pending if self.seconds < t < seconds]
        # Commit all coupled states together, including faults at a surface.
        candidate = copy.deepcopy(self)
        try:
            if inside:
                # A separation may split the requested interval. Keep BOTH
                # pieces private: failure after release must not commit the
                # first piece's propulsion, release or trajectory state.
                candidate.advance(min(inside))
                candidate.advance(seconds)
            else:
                candidate._advance_translation(seconds)
        except (ValueError, OverflowError) as error:
            self.fault = str(error)
            raise ValueError(self.fault) from error
        self.__dict__.update(candidate.__dict__)

    def _advance_translation(self, seconds):
        dt = seconds-self.seconds
        mass = self.mass
        before = {k:(s['burned'],s['impulse']) for k,s in self.stages.items()}
        event_count = len(self.events)
        SaturnPropulsion.advance(self, seconds)
        consumed = sum(s['burned']-before[k][0] for k,s in self.stages.items())
        impulse = sum(s['impulse']-before[k][1] for k,s in self.stages.items())
        # Effective exhaust velocity gives the exact isolated rocket delta-v
        # for this slice; simultaneous unequal engines use mass-weighted ve.
        dv = impulse/consumed * (-math.log1p(-consumed/mass)) if consumed else 0.
        acceleration = [x*dv/dt if dt else 0. for x in self.direction]
        self.position,self.velocity = self._integrate(self.position,self.velocity,dt,acceleration)
        for body in self.bodies:
            body['position_m'],body['velocity_m_s'] = self._integrate(
                body['position_m'],body['velocity_m_s'],dt,[0.,0.,0.])
        retained_mass = mass-consumed
        for event in self.events[event_count:]:
            if event['kind'] not in ('separated','aft_interstage_released'):
                continue
            name = event['stage'] if event['kind']=='separated' else 'SII_AFT'
            if name=='SII_AFT':
                released = self.stages['SII']['config']['aft_interstage_kg']
            else:
                s=self.stages[name]
                released=s['config']['dry_kg']+s['fuel']+s['oxidizer']
                if name=='SII' and not any(b['name']=='SII_AFT' for b in self.bodies):
                    released+=s['config']['aft_interstage_kg']
            if released == 0:
                continue
            retained_mass -= released
            positive(retained_mass,'Retained mass')
            prior = self.velocity[:]
            j=self.release_impulses[name]
            # Positive supplied impulse acts on released body; equal reaction
            # acts on retained vehicle. Both are collocated point masses.
            released_velocity=[prior[i]+j[i]/released for i in range(3)]
            self.velocity=[prior[i]-j[i]/retained_mass for i in range(3)]
            residual=[retained_mass*self.velocity[i]+released*released_velocity[i]
                      -(retained_mass+released)*prior[i] for i in range(3)]
            if any(abs(x)>1e-8*max(1.,abs((retained_mass+released)*prior[i])) for i,x in enumerate(residual)):
                raise ValueError('Release momentum conservation failure')
            self.bodies.append(dict(name=name,mass_kg=released,position_m=self.position[:],
                                    velocity_m_s=released_velocity,released_seconds=self.seconds))
            self.release_records.append(dict(name=name,seconds=self.seconds,impulse_ns=j[:],
                                             momentum_residual_kg_m_s=residual))
        if not math.isclose(retained_mass,self.mass,rel_tol=1e-10,abs_tol=1e-8):
            raise ValueError('Translation/propulsion mass mismatch')

    def snapshot(self):
        result=super().snapshot()
        result['translation']=dict(position_m=self.position[:],velocity_m_s=self.velocity[:],
            bodies=copy.deepcopy(self.bodies),releases=copy.deepcopy(self.release_records),
            configuration=copy.deepcopy(self.translation_configuration),
            model='inertial point masses, supplied fixed thrust direction, gravity, instantaneous release impulses',
            attitude_control_modeled=False,aerodynamics_modeled=False,flight_calibration_verified=False)
        result['trajectory_modeled']=True
        return result


def bench_translation():
    return dict(position_m=[2000000.,0.,0.],velocity_m_s=[0.,20.,0.],
                thrust_direction=[1.,0.,0.],mu_m3_s2=1.e9,radius_m=1.e6,gravity=None,
                release_impulse_ns={'SIC':[-10.,0.,0.],'SII':[-10.,0.,0.],'SII_AFT':[0.,-1.,0.]},
                provenance='Synthetic point-mass acceptance fixture, not Apollo flight data')

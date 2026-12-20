"""Nominal armed Earth landing sequencer and lumped parachute mechanics.

NVR-6431 Vol I, printed pp5,7,8,57,58: barostat sequence, reefing delays,
single-canopy drag areas. Inflation, suspension and released masses below are
explicit estimates. No canopy structural, water-impact or historical qualification.
"""
import copy
import hashlib
import math
from pathlib import Path
from reference_frames import rotate, inverse, vector
from rigid_body import cross, dot
from landing_barostat import LandingBarostat

SOURCE = 'references/Apollo-ELS-19740011560.pdf'
SHA256 = '803fedfd7527290ecb34bd6de7aaac0911bcb8f0c98285a10d03223ddca5b482'
FT = .3048


def configuration():
    return dict(armed=True, available_mains=3, inflation_s=.7, pilot_extraction_s=1.,
                suspension_lever_m=1.5, damping_ratio=.7,
                cluster_efficiency=2*(13000*.45359237)*9.80665/(1.225*(31.4*FT)**2*(3*4200*FT**2)),
                cover_mass_kg=90., drogue_mass_kg=40.,
                provenance='Estimated inflation/extraction, suspension and lumped cover/drogue masses. Cluster efficiency inferred from Figure13 three-canopy 13000 lb, 31.4 ft/s sea-level design bound at rho=1.225 kg/m3; not measured flight data. Source nominal barostat heights treated as geometric ISA altitude. No weather, canopy elasticity, oscillation, detached-body aerodynamics or water dynamics qualification.')


class EarthLanding:
    def __init__(self, config):
        if not isinstance(config, dict) or set(config)-{'barostat'} != set(configuration()):
            raise ValueError('Complete explicit Earth landing configuration required')
        if type(config['armed']) is not bool or type(config['available_mains']) is not int or not 0 <= config['available_mains'] <= 3:
            raise ValueError('Explicit arming and zero to three available mains required')
        for k in set(config)-{'armed', 'available_mains', 'provenance','barostat'}:
            if type(config[k]) not in (float, int) or not math.isfinite(config[k]) or config[k] <= 0:
                raise ValueError('Positive finite landing coefficient required: '+k)
        if config['cluster_efficiency'] > 1: raise ValueError('Cluster efficiency exceeds unity')
        if not isinstance(config['provenance'], str) or not config['provenance'].strip():
            raise ValueError('Landing provenance required')
        self.barostat=LandingBarostat(config['barostat']) if 'barostat' in config else None
        self.config = copy.deepcopy(config)
        self.cover = self.drogue = self.main = None
        self.events = []; self.area = 0.; self.last = None; self.impact = None
        self.released_mass = 0.

    def _event(self, name, seconds, mass=0.):
        self.events.append(dict(name=name, seconds=seconds, released_mass_kg=mass))
        self.released_mass += mass

    def command(self, stage, seconds):
        """Explicit abort/crew deployment; nominal barostat operation is unchanged."""
        if stage not in ('cover', 'drogue', 'main') or type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds < 0:
            raise ValueError('Valid deployment stage and finite nonnegative epoch required')
        if self.events and seconds < max(e['seconds'] for e in self.events):
            raise ValueError('Deployment command precedes prior event')
        if not self.config['armed'] or self.impact is not None: return 0.
        if getattr(self,stage) is not None: return 0.
        if stage=='drogue' and self.cover is None or stage=='main' and self.drogue is None:
            raise ValueError('Ordered cover, drogue and main deployment required')
        name,mass={'cover':('apex_cover_release',self.config['cover_mass_kg']),
                   'drogue':('drogue_line_stretch',0.),
                   'main':('drogue_disconnect_pilot_deploy',self.config['drogue_mass_kg'])}[stage]
        setattr(self,stage,seconds);self._event(name,seconds,mass);return mass

    def advance(self, seconds, altitude, descending,ambient_pressure_pa=None):
        """Latch barostats at a plant boundary (maximum latency one 20 ms slice).

        Mass releases are represented at the COM, without separation impulse;
        the vehicle retains an explicit released-momentum ledger.
        """
        if any(type(x) not in (int, float) or not math.isfinite(x) for x in (seconds, altitude)) or seconds < 0 or type(descending) is not bool:
            raise ValueError('Finite time/altitude and explicit descent state required')
        if self.barostat is not None:self.barostat.advance(seconds,ambient_pressure_pa)
        reached=lambda height:self.barostat.reached(height) if self.barostat is not None else altitude<=height
        if not self.config['armed'] or self.impact is not None: return 0.
        before = self.released_mass
        if descending:
            if reached(24000*FT) and self.cover is None:
                self.cover = seconds; self._event('apex_cover_release', seconds, self.config['cover_mass_kg'])
            if reached(23700*FT) and self.drogue is None:
                self.drogue = seconds; self._event('drogue_line_stretch', seconds)
            if reached(10750*FT) and self.main is None:
                self.main = seconds; self._event('drogue_disconnect_pilot_deploy', seconds, self.config['drogue_mass_kg'])
        inflate = self.config['inflation_s']
        ramp = lambda t: max(0., min(1., t/inflate))
        if self.main is not None:
            t = seconds-self.main-self.config['pilot_extraction_s']
            # Source Fig13 individual drag areas, ft^2: 200, 1000, 4200.
            a = 200*ramp(t)+800*ramp(t-6)+3200*ramp(t-10)
            self.area = self.config['available_mains']*a*FT**2*self.config['cluster_efficiency']
            for delay, name in ((0, 'main_line_stretch'), (6, 'main_second_reef'), (10, 'main_full_open')):
                if self.config['available_mains'] and t >= delay and not any(e['name'] == name for e in self.events):
                    self._event(name, self.main+self.config['pilot_extraction_s']+delay)
            if not self.config['available_mains'] and t>=0 and not any(e['name']=='main_deployment_failed' for e in self.events):
                self._event('main_deployment_failed',self.main+self.config['pilot_extraction_s'])
        elif self.drogue is not None:
            t = seconds-self.drogue
            self.area = 2*(65*ramp(t)+49*ramp(t-10))*FT**2
            if t >= 10 and not any(e['name'] == 'drogue_disreef' for e in self.events):
                self._event('drogue_disreef', self.drogue+10)
        return self.released_mass-before

    @property
    def rcs_inhibited(self):
        # Explicit fixture crew action at drogue deployment, not an AGC output.
        return self.drogue is not None

    def forces(self, relative_velocity, rho, attitude, rates, inertia):
        v = vector(relative_velocity, 3, 'Canopy relative velocity')
        rates = vector(rates, 3, 'Canopy body rate')
        if type(rho) not in (float, int) or not math.isfinite(rho) or rho < 0:
            raise ValueError('Nonnegative finite canopy density required')
        speed = math.hypot(*v); tension = .5*rho*speed**2*self.area
        force = [-tension*x/speed for x in v] if speed else [0.]*3
        # Lumped axial riser: the apex points toward the canopy, opposite Vair.
        target = rotate(inverse(attitude), [-x/speed for x in v]) if speed else [1.,0.,0.]
        stiffness = tension*self.config['suspension_lever_m']
        align = cross([1.,0.,0.], target)
        torque = [stiffness*x for x in align]
        for i in (1, 2):
            torque[i] -= 2*self.config['damping_ratio']*math.sqrt(max(0., inertia[i][i]*stiffness))*rates[i]
        self.last = dict(drag_area_m2=self.area, tension_n=tension,
                         force_inertial_n=force, torque_body_nm=torque)
        return copy.deepcopy(self.last)

    def contact(self, seconds, position, velocity, attitude, rate, rotation, mass):
        relative = [a-b for a,b in zip(velocity, cross(rotation, position))]
        radius = math.hypot(*position); vertical = dot(relative, position)/radius
        self.impact = dict(seconds=seconds, position_m=position[:], velocity_inertial_m_s=velocity[:],
                           velocity_relative_water_m_s=relative, downward_speed_m_s=-vertical,
                           horizontal_speed_m_s=math.sqrt(max(0., dot(relative, relative)-vertical**2)),
                           body_to_inertial=attitude[:], body_rate_rad_s=rate[:], mass_kg=mass,
                           kinetic_energy_relative_water_j=.5*mass*dot(relative, relative),
                           water_response_modeled=False, state_is_preimpact=True)
        self._event('water_contact_terminal', seconds)

    def snapshot(self):
        return dict(configuration=copy.deepcopy(self.config), events=copy.deepcopy(self.events),
                    drag_area_m2=self.area, released_mass_kg=self.released_mass,
                    **({'barostat':self.barostat.snapshot()} if self.barostat is not None else {}),rcs_inhibited=self.rcs_inhibited, last=copy.deepcopy(self.last), impact=copy.deepcopy(self.impact),
                    source=SOURCE, source_sha256=SHA256, historical_flight_validated=False,
                    canopy_structural_validation=False, water_response_modeled=False)


def verify_source():
    if hashlib.sha256(Path(SOURCE).read_bytes()).hexdigest() != SHA256:
        raise ValueError('Earth landing source identity mismatch')
    return dict(file=SOURCE, sha256=SHA256, printed_pages=[5,7,8,57,58],
                url='https://ntrs.nasa.gov/api/citations/19740011560/downloads/19740011560.pdf')

"""Optional rotating-air CM entry forces and convective-heating diagnostic.

NASA Glenn metric atmosphere below 32 km; explicitly estimated exponential
continuation above. No weather, rarefied-gas correction, ablation, radiation,
parachutes or splashdown is inferred. Aerodynamic coefficients are caller data.
"""
import copy
import math
from reference_frames import vector, rotate, inverse
from rigid_body import cross, dot

ATMOSPHERE_SOURCE = 'https://www.grc.nasa.gov/www/k-12/airplane/atmosmet.html'
HEATING_SOURCE = 'https://tfaws.nasa.gov/TFAWS12/Proceedings/Aerothermodynamics%20Course.pdf'


def density(altitude_m, upper_scale_height_m):
    if any(type(x) not in (int, float) or not math.isfinite(x) for x in (altitude_m, upper_scale_height_m)) or altitude_m < 0 or upper_scale_height_m <= 0:
        raise ValueError('Nonnegative altitude and positive upper scale height required')
    h = min(altitude_m, 32000.)
    if h < 11000.:
        t = 15.04 - .00649*h
        p = 101.29*((t+273.1)/288.08)**5.256
    elif h < 25000.:
        t = -56.46
        p = 22.65*math.exp(1.73-.000157*h)
    else:
        t = -131.21+.00299*h
        p = 2.488*((t+273.1)/216.6)**-11.388
    return p/(.2869*(t+273.1))*math.exp(-max(0., altitude_m-32000.)/upper_scale_height_m)


def pressure(altitude_m,upper_scale_height_m):
    """Pressure in Pa, using the same temperature/density as entry forces."""
    rho=density(altitude_m,upper_scale_height_m)
    h=min(altitude_m,32000.)
    t=15.04-.00649*h if h<11000. else -56.46 if h<25000. else -131.21+.00299*h
    return rho*.2869*(t+273.1)*1000.


def convective_heat_flux(rho, speed, nose_radius):
    if any(type(v) not in (int, float) or not math.isfinite(v) or v < 0 for v in (rho, speed, nose_radius)) or nose_radius == 0:
        raise ValueError('Finite nonnegative density/speed and positive nose radius required')
    # NASA TFAWS 2012 p29 example: output W/m2 (divide by 1e4 for W/cm2).
    return 1.7415e-4*math.sqrt(rho/nose_radius)*speed**3


class CmEntryEnvironment:
    def __init__(self, config):
        keys = {'area_m2', 'drag_coefficient', 'lift_drag', 'nose_radius_m',
                'rotation_rad_s', 'upper_scale_height_m', 'density_multiplier',
                'trim_alpha_rad', 'pitch_stiffness_per_rad', 'yaw_stiffness_per_rad',
                'rate_damping_s', 'reference_length_m', 'provenance'}
        if not isinstance(config, dict) or set(config) != keys:
            raise ValueError('Complete entry environment definition required')
        for k in keys-{'rotation_rad_s', 'provenance', 'trim_alpha_rad'}:
            x = config[k]
            if type(x) not in (int, float) or not math.isfinite(x) or x < 0:
                raise ValueError('Finite nonnegative entry coefficient required: '+k)
        for k in ('area_m2', 'drag_coefficient', 'nose_radius_m', 'upper_scale_height_m', 'reference_length_m'):
            if config[k] <= 0: raise ValueError('Positive entry coefficient required: '+k)
        x = config['trim_alpha_rad']
        if type(x) not in (int, float) or not math.isfinite(x) or abs(x) >= math.pi/2:
            raise ValueError('Trim alpha must be within 90 degrees')
        vector(config['rotation_rad_s'], 3, 'Atmosphere rotation')
        if not isinstance(config['provenance'], str) or not config['provenance'].strip():
            raise ValueError('Entry coefficient provenance required')
        self.config = copy.deepcopy(config)
        self.heat_load = 0.; self.peak_heat_flux = 0.; self.peak_dynamic_pressure = 0.
        self.last = None

    def evaluate(self, position, velocity, attitude, rate, radius):
        p = vector(position, 3, 'Entry position'); v = vector(velocity, 3, 'Entry velocity')
        rate = vector(rate, 3, 'Entry body rate'); c = self.config
        if type(radius) not in (int, float) or not math.isfinite(radius) or radius <= 0:
            raise ValueError('Positive surface radius required')
        altitude = math.hypot(*p)-radius
        rho = density(altitude, c['upper_scale_height_m'])*c['density_multiplier']
        relative = [a-b for a,b in zip(v, cross(c['rotation_rad_s'], p))]
        speed = math.hypot(*relative); q = .5*rho*speed*speed
        force = [0.,0.,0.]; torque = [0.,0.,0.]; alpha = beta = 0.
        if speed > 1e-12:
            wind = [-x/speed for x in relative]
            # Same lift axis convention as original CM_BODY_ATTITUDE UL:
            # -Vrel crossed with the body Y axis, projected perpendicular to V.
            lift = cross(wind, rotate(attitude, [0.,1.,0.]))
            n = math.hypot(*lift)
            lift = [x/n for x in lift] if n > 1e-12 else [0.,0.,0.]
            drag = q*c['area_m2']*c['drag_coefficient']
            force = [drag*(wind[i]+c['lift_drag']*lift[i]) for i in range(3)]
            body = rotate(inverse(attitude), relative)
            alpha = math.atan2(-body[2], -body[0])
            beta = math.asin(max(-1., min(1., body[1]/speed)))
            error = (alpha-c['trim_alpha_rad']+math.pi)%(2*math.pi)-math.pi
            scale = q*c['area_m2']*c['reference_length_m']
            torque = [-scale*c['rate_damping_s']*x for x in rate]
            torque[1] -= scale*c['pitch_stiffness_per_rad']*error
            torque[2] -= scale*c['yaw_stiffness_per_rad']*beta
        return dict(altitude_m=altitude, density_kg_m3=rho, airspeed_m_s=speed,
                    dynamic_pressure_pa=q, force_inertial_n=force, torque_body_nm=torque,
                    relative_velocity_m_s=relative, alpha_rad=alpha, beta_rad=beta,
                    convective_heat_flux_w_m2=convective_heat_flux(rho, speed, c['nose_radius_m']))

    def record(self, result, dt):
        self.last = copy.deepcopy(result)
        self.heat_load += result['convective_heat_flux_w_m2']*dt
        self.peak_heat_flux = max(self.peak_heat_flux, result['convective_heat_flux_w_m2'])
        self.peak_dynamic_pressure = max(self.peak_dynamic_pressure, result['dynamic_pressure_pa'])

    def snapshot(self):
        return dict(configuration=copy.deepcopy(self.config), last=copy.deepcopy(self.last),
                    convective_heat_load_j_m2=self.heat_load, peak_heat_flux_w_m2=self.peak_heat_flux,
                    peak_dynamic_pressure_pa=self.peak_dynamic_pressure,
                    atmosphere_source=ATMOSPHERE_SOURCE, heating_source=HEATING_SOURCE,
                    upper_atmosphere_is_estimate=True, thermal_protection_validated=False,
                    historical_flight_validated=False)


def estimated_configuration():
    return dict(area_m2=12., drag_coefficient=1.2, lift_drag=.27, nose_radius_m=4.7,
                rotation_rad_s=[0.,0.,7.2921151467e-5], upper_scale_height_m=7000., density_multiplier=1.,
                trim_alpha_rad=math.radians(-18.97), pitch_stiffness_per_rad=.08,
                yaw_stiffness_per_rad=.08, rate_damping_s=.08, reference_length_m=3.9,
                provenance='Engineering estimates: fixed CD/area/nose radius, stiffness/damping, 7 km upper density scale; source PAD nominal L/D .27 and alpha -18.97 deg. NASA Glenn lower atmosphere. No mission calibration or TPS qualification.')

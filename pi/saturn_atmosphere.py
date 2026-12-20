"""Explicit rotating-atmosphere drag over a shared reference surface; no default flight calibration."""
import math
from reference_frames import vector, rotate
from rigid_body import cross
from reference_surface import ReferenceSurface


class SaturnAtmosphere:
    def __init__(self, config, surface=None):
        required = {'radius_m', 'angular_velocity_inertial_rad_s', 'profile', 'stages', 'provenance'}
        if not isinstance(config, dict) or set(config) != required:
            raise ValueError('Explicit atmosphere configuration required')
        if not isinstance(config['provenance'], str) or not config['provenance'].strip():
            raise ValueError('Atmosphere provenance required')
        self.radius = float(config['radius_m'])
        if not math.isfinite(self.radius) or self.radius <= 0:
            raise ValueError('Positive atmosphere radius required')
        self.surface=ReferenceSurface(self.radius) if surface is None else surface
        if self.radius!=self.surface.a:raise ValueError('Atmosphere and vehicle reference surfaces disagree')
        self.omega = vector(config['angular_velocity_inertial_rad_s'], 3, 'Atmosphere rotation')
        self.profile = []
        self.pressures = []
        for row in config['profile']:
            if set(row)-{'altitude_m', 'density_kg_m3', 'wind_inertial_m_s','pressure_pa'} or not {'altitude_m', 'density_kg_m3', 'wind_inertial_m_s'} <= set(row):
                raise ValueError('Altitude, density and explicit inertial wind required')
            h, rho = float(row['altitude_m']), float(row['density_kg_m3'])
            if not all(math.isfinite(x) for x in (h, rho)) or rho < 0:
                raise ValueError('Finite altitude and nonnegative density required')
            if self.profile and h <= self.profile[-1][0]:
                raise ValueError('Strictly increasing atmosphere altitudes required')
            if 'pressure_pa' in row:
                pressure=float(row['pressure_pa'])
                if not math.isfinite(pressure) or pressure<0:raise ValueError('Nonnegative finite atmosphere pressure required')
                self.pressures.append(pressure)
            self.profile.append((h, rho, vector(row['wind_inertial_m_s'], 3, 'Wind')))
        if len(self.profile) < 2:
            raise ValueError('At least two atmosphere samples required')
        if self.pressures and len(self.pressures)!=len(self.profile):raise ValueError('Pressure required at every atmosphere altitude')
        self.stages = {}
        if set(config['stages']) != {'SIC', 'SII', 'SIVB'}:
            raise ValueError('Aerodynamics for every retained stage required')
        for name, row in config['stages'].items():
            if set(row) != {'drag_area_m2', 'center_body_m'}:
                raise ValueError('Explicit Cd times area and force center required')
            area = float(row['drag_area_m2'])
            if not math.isfinite(area) or area < 0:
                raise ValueError('Nonnegative drag area required')
            self.stages[name] = (area, vector(row['center_body_m'], 3, 'Drag center'))

    def pressure(self, position):
        if not self.pressures:raise ValueError('Atmosphere pressure profile required')
        altitude=self.surface.height(position)
        if not self.profile[0][0]<=altitude<=self.profile[-1][0]:raise ValueError('Atmosphere altitude outside supplied coverage')
        for i,(a,b) in enumerate(zip(self.profile,self.profile[1:])):
            if altitude<=b[0]:
                fraction=(altitude-a[0])/(b[0]-a[0])
                return self.pressures[i]+fraction*(self.pressures[i+1]-self.pressures[i])

    def air_state(self, position, velocity):
        """Density and wind-relative inertial velocity at a physical point."""
        position = vector(position, 3, 'Atmosphere sample position')
        velocity = vector(velocity, 3, 'Atmosphere sample velocity')
        altitude = self.surface.height(position)
        if not self.profile[0][0] <= altitude <= self.profile[-1][0]:
            raise ValueError('Atmosphere altitude outside supplied coverage')
        for a, b in zip(self.profile, self.profile[1:]):
            if altitude <= b[0]:
                f = (altitude-a[0])/(b[0]-a[0])
                rho = a[1]+f*(b[1]-a[1])
                wind = [x+f*(y-x) for x,y in zip(a[2],b[2])]
                break
        air = [x+y for x,y in zip(cross(self.omega,position),wind)]
        return rho, [x-y for x,y in zip(velocity,air)]

    def wrench(self, position, velocity, attitude, center, stage, body_rate):
        area, point = self.stages[stage]
        arm = [x - y for x, y in zip(point, center)]
        position = [x + y for x, y in zip(position, rotate(attitude, arm))]
        velocity = [x + y for x, y in zip(velocity, rotate(attitude, cross(body_rate, arm)))]
        rho, relative = self.air_state(position, velocity)
        speed = math.hypot(*relative)
        inertial = [-.5 * rho * speed * area * x for x in relative]
        inverse = [attitude[0]] + [-x for x in attitude[1:]]
        force = rotate(inverse, inertial)
        torque = cross([x - y for x, y in zip(point, center)], force)
        return force, torque

"""Supplied terrain-ray quadrature and three-beam Doppler reconstruction.

Weights are effective illuminated-area times gain quadrature weights. A scalar
terrain reflectivity and inverse fourth-power range weight each return. These
are user-supplied numerical assumptions, not calibrated lunar backscatter/RCS.
"""
import copy
import math
from reference_frames import vector, rotate, quaternion
from rigid_body import cross, dot
from radar_frequency_tracker import FrequencyTracker
from landing_altimeter import LandingAltimeter

C=299792458.0

def unit(value):
    value=vector(value,3,"Landing beam direction")
    length=math.hypot(*value)
    if length==0:raise ValueError("Nonzero landing beam direction required")
    return [x/length for x in value]

def inverse_rows(rows):
    a,b,c=rows
    determinant=dot(a,cross(b,c))
    if abs(determinant)<1e-5:raise ValueError("Landing Doppler geometry is singular or ill-conditioned")
    # Columns of inverse, used to combine three line-of-sight speeds.
    return [[v/determinant for v in cross(b,c)],
            [v/determinant for v in cross(c,a)],
            [v/determinant for v in cross(a,b)]]

def rays(config):
    if not isinstance(config,list) or not 1<=len(config)<=64:
        raise ValueError("A beam requires 1 to 64 quadrature rays")
    result=[]
    for row in config:
        if not isinstance(row,dict) or set(row)!={"direction_navigation","weight"}:
            raise ValueError("Complete beam ray required")
        w=row["weight"]
        if type(w) not in (int,float) or not math.isfinite(w) or not 0<w<=1e6:
            raise ValueError("Positive finite quadrature weight required")
        result.append((unit(row["direction_navigation"]),w))
    return result

class LandingRadarBeams:
    def __init__(self,config,terrain):
        keys={"doppler_frequency_hz","reference_range_m","velocity_beams","altimeter_rays",
              "minimum_altimeter_return_weight","tracker","provenance","position"}
        if not isinstance(config,dict) or set(config)-keys-{'altimeter_fm'} or keys-set(config):
            raise ValueError("Complete landing radar beam configuration required")
        if terrain is None:raise ValueError("Landing beam integration requires explicit terrain")
        if not isinstance(config["provenance"],str) or not config["provenance"].strip():
            raise ValueError("Beam provenance required")
        for key in ("doppler_frequency_hz","reference_range_m","minimum_altimeter_return_weight"):
            v=config[key]
            if type(v) not in (int,float) or not math.isfinite(v) or v<=0:
                raise ValueError("Positive finite beam scales required")
        if not 1e6<=config["doppler_frequency_hz"]<=1e12 or not 1<=config["reference_range_m"]<=1e6:
            raise ValueError("Beam scales outside supported envelope")
        beams=config["velocity_beams"]
        if not isinstance(beams,list) or len(beams)!=3:
            raise ValueError("Exactly three Doppler beams required")
        if type(config["position"]) is not int or config["position"] not in (1,2):
            raise ValueError("Explicit landing antenna position required")
        self.directions=[]
        self.rays=[]
        for beam in beams:
            if not isinstance(beam,dict) or set(beam)!={"direction_navigation","rays"}:
                raise ValueError("Complete Doppler beam required")
            direction=unit(beam["direction_navigation"])
            samples=rays(beam["rays"])
            if any(dot(direction,d)<=0 for d,w in samples):
                raise ValueError("Quadrature ray outside beam forward hemisphere")
            self.directions.append(direction)
            self.rays.append(samples)
        self.inverse=inverse_rows(self.directions)
        self.altimeter=rays(config["altimeter_rays"])
        self.altimeter_fm=LandingAltimeter(config['altimeter_fm']) if 'altimeter_fm' in config else None
        self.trackers=[FrequencyTracker(config["tracker"]) for _ in range(3)]
        self.config=copy.deepcopy(config)
        self.last=None
        self.last_time=None

    def evaluate(self,position,velocity,navigation_to_inertial,terrain,elapsed):
        if type(elapsed) not in (int,float) or not math.isfinite(elapsed) or elapsed<0 or (
                self.last_time is not None and elapsed<self.last_time):
            raise ValueError("Landing beam time must be finite and monotonic")
        navigation_to_inertial=quaternion(navigation_to_inertial)
        position=vector(position,3,"Landing radar position")
        velocity=vector(velocity,3,"Landing radar velocity")
        def integrate(samples):
            echoes=[]
            for direction,weight in samples:
                inertial=rotate(navigation_to_inertial,direction)
                echo=terrain.ray(position,inertial,elapsed)
                # Nearest opaque surface blocks more distant faces, even if dark.
                if echo is None or not echo["radar_return"] or echo["distance_m"]<=1e-6:
                    continue
                power=weight*echo["reflectivity"]*(self.config["reference_range_m"]/echo["distance_m"])**4
                if not math.isfinite(power):raise ValueError("Nonfinite beam return")
                speed=dot([a-b for a,b in zip(velocity,echo["velocity_m_s"])],inertial)
                echoes.append((power,echo["distance_m"],speed))
            total=math.fsum(e[0] for e in echoes)
            if not total:return dict(return_weight=0.,range_m=None,radial_speed_m_s=None,
                                     speed_spread_m_s=None,returning_rays=0)
            normalized=[(p/total,r,v) for p,r,v in echoes]
            speed=math.fsum(p*v for p,r,v in normalized)
            spread=math.sqrt(math.fsum(p*(v-speed)**2 for p,r,v in normalized))
            return dict(return_weight=total,range_m=math.fsum(p*r for p,r,v in normalized),
                        radial_speed_m_s=speed,speed_spread_m_s=spread,returning_rays=len(echoes))
        measurements=[integrate(samples) for samples in self.rays]
        altitude=integrate(self.altimeter)
        # Commit all frequency channels together only after geometry validates.
        trackers=copy.deepcopy(self.trackers)
        states=[]
        factor=2*self.config["doppler_frequency_hz"]/C
        for tracker,m in zip(trackers,measurements):
            frequency=None if m["radial_speed_m_s"] is None else factor*m["radial_speed_m_s"]
            states.append(tracker.update(elapsed,frequency,m["return_weight"]))
        good=all(s["data_good"] for s in states)
        reconstructed=None
        if good:
            speeds=[s["frequency_hz"]/factor for s in states]
            reconstructed=[math.fsum(self.inverse[j][i]*speeds[j] for j in range(3)) for i in range(3)]
        fm_model=copy.deepcopy(self.altimeter_fm)
        fm=None
        range_m=altitude["range_m"] if altitude["return_weight"]>=self.config["minimum_altimeter_return_weight"] else None
        if fm_model:
            fm=fm_model.update(elapsed,altitude["range_m"],altitude["radial_speed_m_s"],
                               altitude["return_weight"] if range_m is not None else 0.,states)
            range_m=fm["range_m"]
        self.trackers=trackers
        self.altimeter_fm=fm_model
        self.last=dict(velocity_navigation_m_s=reconstructed,velocity_good=good,
                       range_m=range_m,altimeter_fm=fm,
                       altimeter=altitude,beams=[dict(m,tracker=t) for m,t in zip(measurements,states)],
                       seconds=elapsed)
        self.last_time=elapsed
        return copy.deepcopy(self.last)

    def snapshot(self):
        return dict(configuration=copy.deepcopy(self.config),last=copy.deepcopy(self.last),
                    model="three-beam power-centroid terrain quadrature; supplied effective area/gain weights",
                    flight_calibration_verified=False)

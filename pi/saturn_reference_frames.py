"""PACSS10/13 position, velocity and acceleration transformations.

D5-15560-12 Appendix A defines an Earth-fixed launch-site origin (PACSS10)
and a geocentric frame fixed at GRR (PACSS13). X is geodetic up, Z downrange,
Y completes the right-handed basis. Earth constants and epoch are explicit.
These frames describe the IU reference point, not automatically the COM.
"""
import math
from reference_frames import vector
from rigid_body import cross


def finite(x,label):
    if type(x) not in (int,float) or not math.isfinite(x):raise ValueError('Finite '+label+' required')
    return float(x)


class SaturnReferenceFrames:
    def __init__(self,*,latitude_deg,longitude_deg,flight_azimuth_deg,
                 semi_major_m,flattening,earth_rate_rad_s,grr_range_seconds,provenance):
        lat=finite(latitude_deg,'geodetic latitude');lon=finite(longitude_deg,'longitude')
        az=finite(flight_azimuth_deg,'flight azimuth');a=finite(semi_major_m,'ellipsoid major radius')
        f=finite(flattening,'ellipsoid flattening');rate=finite(earth_rate_rad_s,'Earth rate')
        if not -90<=lat<=90 or not -180<=lon<=180 or not 0<=az<360:raise ValueError('Invalid geographic angle')
        if a<=0 or not 0<=f<1 or rate<=0:raise ValueError('Positive radius/rate and oblate ellipsoid required')
        if not isinstance(provenance,str) or not provenance.strip():raise ValueError('Earth-model provenance required')
        self.semi_major=a;self.flattening=f
        self.grr=finite(grr_range_seconds,'GRR range time');self.rate=rate;self.provenance=provenance
        lat,lon,az=map(math.radians,(lat,lon,az));sl,cl=math.sin(lat),math.cos(lat);so,co=math.sin(lon),math.cos(lon)
        up=[cl*co,cl*so,sl];north=[-sl*co,-sl*so,cl];east=[-so,co,0.]
        down=[math.cos(az)*n+math.sin(az)*e for n,e in zip(north,east)]
        self.basis=[up,cross(down,up),down]
        e2=f*(2-f);n=a/math.sqrt(1-e2*sl*sl)
        self.origin=[n*cl*co,n*cl*so,n*(1-e2)*sl]
        self.omega=[0.,0.,rate]

    def _local(self,v):return [sum(a*b for a,b in zip(row,v)) for row in self.basis]
    def _earth(self,v):return [sum(self.basis[j][i]*v[j] for j in range(3)) for i in range(3)]
    def _rotate(self,v,t):
        angle=self.rate*(finite(t,'range time')-self.grr)
        if not math.isfinite(angle):raise ValueError('Earth rotation angle overflow')
        c,s=math.cos(angle),math.sin(angle)
        return [c*v[0]-s*v[1],s*v[0]+c*v[1],v[2]]

    def to_navigation(self,range_seconds,position_m,velocity_m_s,acceleration_m_s2):
        """PACSS10 -> PACSS13, including transport/Coriolis/centripetal terms."""
        p=self._earth(vector(position_m,3,'Position'));p=[a+b for a,b in zip(p,self.origin)]
        v=self._earth(vector(velocity_m_s,3,'Velocity'));a=self._earth(vector(acceleration_m_s2,3,'Acceleration'))
        transport=cross(self.omega,p);coriolis=cross(self.omega,v);centripetal=cross(self.omega,transport)
        result=[self._local(self._rotate(x,range_seconds)) for x in
                (p,[x+y for x,y in zip(v,transport)],[x+2*y+z for x,y,z in zip(a,coriolis,centripetal)])]
        return self._state(range_seconds,'PACSS13',result)

    def to_launch_site(self,range_seconds,position_m,velocity_m_s,acceleration_m_s2):
        """PACSS13 -> PACSS10; acceleration is a coordinate derivative, not a sensor reading."""
        t=finite(range_seconds,'range time');reverse=2*self.grr-t
        p,v,a=[self._rotate(self._earth(vector(x,3,label)),reverse) for x,label in
               ((position_m,'Position'),(velocity_m_s,'Velocity'),(acceleration_m_s2,'Acceleration'))]
        v=[x-y for x,y in zip(v,cross(self.omega,p))]
        coriolis=cross(self.omega,v);centripetal=cross(self.omega,cross(self.omega,p))
        a=[x-2*y-z for x,y,z in zip(a,coriolis,centripetal)]
        result=[self._local(x) for x in ([x-y for x,y in zip(p,self.origin)],v,a)]
        return self._state(t,'PACSS10',result)

    def geodetic_state(self,range_seconds,position_m,velocity_m_s):
        """Observe a PACSS13 point using the configured reference ellipsoid.

        Speed is space-fixed. Longitude alone needs the epoch rotation; height
        is ellipsoidal normal height, never radius minus a spherical radius.
        """
        t=finite(range_seconds,'range time')
        p=self._rotate(self._earth(vector(position_m,3,'Position')),2*self.grr-t)
        v=vector(velocity_m_s,3,'Velocity');x,y,z=p;rho=math.hypot(x,y)
        if math.hypot(*p)<self.semi_major*(1-self.flattening):raise ValueError('Geodetic observation requires a point outside the polar-radius sphere')
        e2=self.flattening*(2-self.flattening)
        lat=math.atan2(z,rho*(1-e2))
        for _ in range(100):
            n=self.semi_major/math.sqrt(1-e2*math.sin(lat)**2)
            updated=math.atan2(z+e2*n*math.sin(lat),rho)
            if abs(updated-lat)<1e-14:lat=updated;break
            lat=updated
        else:raise ValueError('Geodetic latitude did not converge')
        height=rho*math.cos(lat)+z*math.sin(lat)-self.semi_major*math.sqrt(1-e2*math.sin(lat)**2)
        speed=math.hypot(*v)
        if not all(math.isfinite(a) for a in (height,speed)):raise ValueError('Geodetic observation overflow')
        return dict(range_seconds=t,latitude_deg=math.degrees(lat),longitude_deg=math.degrees(math.atan2(y,x)),
                    altitude_m=height,speed_m_s=speed,velocity_reference='space-fixed speed',
                    semi_major_m=self.semi_major,flattening=self.flattening)

    def _state(self,t,frame,values):
        return dict(range_seconds=finite(t,'range time'),frame=frame,
                    position_m=vector(values[0],3,'Transformed position'),
                    velocity_m_s=vector(values[1],3,'Transformed velocity'),
                    acceleration_m_s2=vector(values[2],3,'Transformed acceleration'),
                    provenance=self.provenance,flight_calibration_verified=False)

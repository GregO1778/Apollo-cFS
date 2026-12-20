"""Tabulated central-frame third-body gravity with explicit epochs and coverage.

Positions/velocities refer to the attracting body relative to the central body
in the same nonrotating axes as the vehicle. No frame conversion or historical
ephemeris is inferred. Cubic Hermite interpolation; extrapolation is rejected.
"""
import bisect,copy,math
from gravity_field import GravityField
from reference_frames import vector

class EphemerisGravity(GravityField):
    def __init__(self,mu,radius,config,ephemeris):
        super().__init__(mu,radius,config)
        if not isinstance(ephemeris,dict) or set(ephemeris)!={'frame','epoch','provenance','bodies'}:raise ValueError('Explicit ephemeris frame, epoch, provenance and bodies required')
        for k in ('frame','epoch','provenance'):
            if not isinstance(ephemeris[k],str) or not ephemeris[k].strip():raise ValueError('Ephemeris '+k+' required')
        bodies=ephemeris['bodies']
        if not isinstance(bodies,list) or not bodies:raise ValueError('Nonempty ephemeris bodies required')
        self.ephemeris=copy.deepcopy(ephemeris);self.epoch_seconds=None;self.tables=[];names=set()
        for b in self.ephemeris['bodies']:
            if not isinstance(b,dict) or set(b)!={'name','mu_m3_s2','records'} or not isinstance(b['name'],str) or not b['name'].strip() or b['name'] in names:raise ValueError('Unique named ephemeris bodies required')
            names.add(b['name']);mu=b['mu_m3_s2']
            if type(mu) not in (int,float) or not math.isfinite(mu) or mu<=0:raise ValueError('Positive third-body gravity constant required')
            if not isinstance(b['records'],list) or len(b['records'])<2:raise ValueError('At least two ephemeris records required')
            times=[]
            for r in b['records']:
                if not isinstance(r,dict) or set(r)!={'seconds','position_m','velocity_m_s'}:raise ValueError('Complete ephemeris state required')
                t=r['seconds']
                if type(t) not in (int,float) or not math.isfinite(t) or times and t<=times[-1]:raise ValueError('Strictly increasing finite ephemeris epochs required')
                times.append(t);r['position_m']=vector(r['position_m'],3,'Ephemeris position');r['velocity_m_s']=vector(r['velocity_m_s'],3,'Ephemeris velocity')
                if not math.hypot(*r['position_m']):raise ValueError('Third body at central origin')
            self.tables.append((b,times))
    def at(self,seconds):
        if type(seconds) not in (int,float) or not math.isfinite(seconds):raise ValueError('Finite gravity evaluation epoch required')
        if any(not times[0]<=seconds<=times[-1] for _,times in self.tables):raise ValueError('Ephemeris coverage exceeded; extrapolation prohibited')
        field=copy.copy(self);field.epoch_seconds=seconds;return field
    def _bodies(self):
        if self.epoch_seconds is None:raise ValueError('Select an ephemeris epoch before gravity evaluation')
        for b,times in self.tables:
            i=min(max(bisect.bisect_right(times,self.epoch_seconds)-1,0),len(times)-2)
            a,z=b['records'][i:i+2];h=times[i+1]-times[i];u=(self.epoch_seconds-times[i])/h
            p=[(2*u**3-3*u*u+1)*x+(u**3-2*u*u+u)*h*v+(-2*u**3+3*u*u)*y+(u**3-u*u)*h*w for x,v,y,w in zip(a['position_m'],a['velocity_m_s'],z['position_m'],z['velocity_m_s'])]
            if not math.hypot(*p):raise ValueError('Interpolated third body at central origin')
            yield b['mu_m3_s2'],p
    def acceleration(self,position):
        p=vector(position,3,'Gravity position');result=super().acceleration(p)
        for mu,r in self._bodies():
            d=[x-y for x,y in zip(r,p)];a=math.hypot(*r);b=math.hypot(*d)
            if not b:raise ValueError('Vehicle at third-body singularity')
            # Near the perturbing body the direct terms do not cancel. Avoid
            # log1p close to -1, where subtracting squared radii loses digits.
            if b<a*.5:
                result=[x+mu*(v/b**3-q/a**3) for x,v,q in zip(result,d,r)]
                continue
            # Difference of inverse cubes, evaluated without far-field cancellation.
            delta=sum(x*x-2*x*y for x,y in zip(p,r))/(a*a)
            correction=math.expm1(-1.5*math.log1p(delta)) if delta>-1 else (a/b)**3-1
            result=[x+mu/(a**3)*(-v+(q-v)*correction) for x,v,q in zip(result,p,r)]
        return vector(result,3,'Third-body acceleration')
    def gradient(self,position):
        p=vector(position,3,'Gravity position');g=super().gradient(p)
        for mu,r in self._bodies():
            d=[x-y for x,y in zip(r,p)];n=math.hypot(*d)
            if not n:raise ValueError('Vehicle at third-body singularity')
            for i in range(3):
                for j in range(3):g[i][j]+=mu/n**3*(3*d[i]*d[j]/n**2-(i==j))
        return g
    def potential(self,position):
        p=vector(position,3,'Gravity position');v=super().potential(p)
        for mu,r in self._bodies():
            a=math.hypot(*r);b=math.dist(r,p)
            if not b:raise ValueError('Vehicle at third-body singularity')
            v+=-mu/b+mu*sum(x*y for x,y in zip(r,p))/a**3
        return v
    def snapshot(self):
        s=super().snapshot();s.update(third_body_ephemeris=copy.deepcopy(self.ephemeris),evaluation_seconds=self.epoch_seconds);return s

def at(field,seconds):return field.at(seconds) if isinstance(field,EphemerisGravity) else field

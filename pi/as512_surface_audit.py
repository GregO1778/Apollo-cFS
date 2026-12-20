"""Independent nearest-point height audit on the oblate AS-512 reference."""
import math
from reference_surface import ReferenceSurface

def height(point, a, b, axis):
    if (len(point)!=3 or len(axis)!=3 or not all(map(math.isfinite, [*point,*axis,a,b]))
        or abs(math.hypot(*axis)-1)>1e-12 or not 0<b<=a):
        raise ValueError('Invalid ellipsoid or position')
    z=math.fsum(x*y for x,y in zip(point,axis))
    r=math.hypot(*(x-z*y for x,y in zip(point,axis)))
    # Lagrange multiplier for nearest point on r^2/a^2+z^2/b^2=1.
    def residual(t):
        return math.hypot(a*r/(a*a+t),b*z/(b*b+t))-1
    lo,hi=-.5*b*b,a*math.hypot(r,z)
    if residual(lo)<=0 or residual(hi)>=0:
        raise ValueError('Outside near-surface/exterior domain')
    for _ in range(80):
        mid=(lo+hi)/2
        if mid==lo or mid==hi:break
        if residual(mid)>0:lo=mid
        else:hi=mid
    return mid*math.hypot(r/(a*a+mid),z/(b*b+mid))

def audit(cfg,rows):
    s=cfg['surface']
    runtime=ReferenceSurface(cfg['radius_m'],s)
    a=s['semi_major_m']
    b=a*(1-s['flattening'])
    axis=s['axis_inertial']
    if len(rows)!=13401:raise ValueError('Missing position samples')
    errors=[]
    for i,row in enumerate(rows):
        if len(row)!=7 or not all(map(math.isfinite,row)) or abs(row[0]-i)>.005:
            raise ValueError('Unexpected payload sample')
        p=row[1:4]
        h=height(p,a,b,axis)
        err=abs(runtime.height(p)-h)
        # Axial dilation by one metre moves any surface point at most
        # one metre. Signed distance is monotone under nested ellipsoids.
        offsets=[h-height(p,a+da,b+db,axis) for da,db in ((1,0),(0,1))]
        if not math.isfinite(err) or err>1e-6 or not all(-1e-6<=x<=1.000001 for x in offsets):
            raise ValueError((i,err,offsets))
        errors.append([err,*offsets,abs(math.hypot(*p)-a-h)])
    return dict(samples=len(rows),maxima={key:dict(metres=max(col),sample=col.index(max(col)))
        for key,col in zip(('solver_error','equatorial_plus_one_m','polar_plus_one_m','sphere_difference'),zip(*errors))},
        scope='Fixed positions, independent axis perturbations. No terrain or trajectory response.',flight_calibrated=False)

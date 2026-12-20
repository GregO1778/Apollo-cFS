"""Coupled rigid carrier and two-axis spring/mass propellant modes.

The supplied mass/inertia include each mode frozen at its attachment point.
Translation is measured at that frozen assembly COM, not the displaced liquid
COM. Internal spring forces are eliminated through a symmetric mass matrix;
they must never be added as an external force on the entire vehicle.

This is a constant-parameter interval model. Tank depletion, parameter
identification and transfer between liquid modes require explicit treatment by
the caller. No Apollo flight calibration is inferred from this solver.
"""
import math
from rigid_body import cross, dot, mv, parallel_axis, physical_inertia
from reference_frames import vector, quaternion, rotate, multiply


def solve_spd(matrix, rhs):
    n=len(rhs);lower=[[0.]*n for _ in range(n)]
    scale=max(abs(x) for row in matrix for x in row)
    for i in range(n):
        for j in range(i+1):
            x=matrix[i][j]-sum(lower[i][k]*lower[j][k] for k in range(j))
            if i==j:
                if not math.isfinite(x) or x<=1e-12*scale:
                    raise ValueError('Nonphysical carrier/mode mass matrix')
                lower[i][j]=math.sqrt(x)
            else:lower[i][j]=x/lower[j][j]
    y=[0.]*n;answer=[0.]*n
    for i in range(n):y[i]=(rhs[i]-sum(lower[i][k]*y[k] for k in range(i)))/lower[i][i]
    for i in range(n-1,-1,-1):answer[i]=(y[i]-sum(lower[k][i]*answer[k] for k in range(i+1,n)))/lower[i][i]
    return answer


class PropellantSlosh:
    def __init__(self,mass_kg,inertia_kg_m2,modes):
        if type(mass_kg) not in (int,float) or not math.isfinite(mass_kg) or mass_kg<=0:
            raise ValueError('Positive finite assembly mass required')
        self.mass=mass_kg;self.inertia=physical_inertia(inertia_kg_m2)
        if not isinstance(modes,list) or not 1<=len(modes)<=8:raise ValueError('One to eight explicit tank modes required')
        self.modes=[]
        for mode in modes:
            required={'mass_kg','attachment_m','frequency_rad_s','damping_ratio','displacement_m','velocity_m_s'}
            if not isinstance(mode,dict) or set(mode)!=required:raise ValueError('Complete explicit slosh mode required')
            m,w,z=(mode[k] for k in ('mass_kg','frequency_rad_s','damping_ratio'))
            if any(type(v) not in (int,float) or not math.isfinite(v) for v in (m,w,z)) or m<=0 or w<0 or z<0:
                raise ValueError('Positive mode mass and nonnegative frequency/damping required')
            self.modes.append(dict(mass_kg=m,attachment_m=vector(mode['attachment_m'],3,'Tank attachment'),
                frequency_rad_s=w,damping_ratio=z,displacement_m=vector(mode['displacement_m'],2,'Slosh displacement'),
                velocity_m_s=vector(mode['velocity_m_s'],2,'Slosh velocity')))
        carrier_mass=self.mass-sum(m['mass_kg'] for m in self.modes)
        if carrier_mass<=0:raise ValueError('Positive rigid carrier mass required')
        moment=[sum(m['mass_kg']*m['attachment_m'][i] for m in self.modes) for i in range(3)]
        carrier_center=[-x/carrier_mass for x in moment]
        shift=parallel_axis(carrier_mass,carrier_center)
        frozen=[parallel_axis(m['mass_kg'],m['attachment_m']) for m in self.modes]
        # Validate the carrier about its own COM, not just the assembled tensor.
        physical_inertia([[self.inertia[i][j]-shift[i][j]-sum(p[i][j] for p in frozen) for j in range(3)] for i in range(3)])

    def acceleration(self,rate,force,torque,coordinates=None):
        omega=vector(rate,3,'Body angular velocity');force=vector(force,3,'External force');torque=vector(torque,3,'External torque')
        if coordinates is None:coordinates=[(m['displacement_m'],m['velocity_m_s']) for m in self.modes]
        if len(coordinates)!=len(self.modes):raise ValueError('One coordinate pair per mode required')
        matrix=[[0.]*6 for _ in range(6)]
        for i in range(3):
            matrix[i][i]=self.mass
            for j in range(3):matrix[3+i][3+j]=self.inertia[i][j]
        bias=[0.,0.,0.,*cross(omega,mv(self.inertia,omega))]
        columns=[];mode_rhs=[];masses=[]
        for mode,(q,qd) in zip(self.modes,coordinates):
            q=vector(q,2,'Slosh displacement');qd=vector(qd,2,'Slosh velocity')
            m=mode['mass_kg'];r0=mode['attachment_m'];r=[r0[0],r0[1]+q[0],r0[2]+q[1]]
            shift=[0.,m*q[0],m*q[1]]
            for j in range(3):
                unit=[float(i==j) for i in range(3)]
                col=cross(unit,shift)
                for i in range(3):matrix[i][3+j]+=col[i];matrix[3+j][i]+=col[i]
            delta=parallel_axis(m,r);base=parallel_axis(m,r0)
            for i in range(3):
                for j in range(3):matrix[3+i][3+j]+=delta[i][j]-base[i][j]
            centr=cross(omega,cross(omega,r));oldcentr=cross(omega,cross(omega,r0))
            coriolis=cross(omega,[0.,2*qd[0],2*qd[1]])
            moving=[a+b for a,b in zip(centr,coriolis)]
            moment=cross(r,moving);oldmoment=cross(r0,oldcentr)
            for i in range(3):bias[i]+=m*(moving[i]-oldcentr[i]);bias[3+i]+=m*(moment[i]-oldmoment[i])
            w=mode['frequency_rad_s'];z=mode['damping_ratio']
            for k,axis in enumerate(([0.,1.,0.],[0.,0.,1.])):
                column=[m*x for x in axis+cross(r,axis)]
                f=-m*(w*w*q[k]+2*z*w*qd[k]+dot(axis,moving))
                columns.append(column);mode_rhs.append(f);masses.append(m)
        rhs=[x-y for x,y in zip(force+torque,bias)]
        for col,f,m in zip(columns,mode_rhs,masses):
            for i in range(6):
                rhs[i]-=col[i]*f/m
                for j in range(6):matrix[i][j]-=col[i]*col[j]/m
        body=solve_spd(matrix,rhs)
        liquid=[(f-dot(col,body))/m for f,col,m in zip(mode_rhs,columns,masses)]
        return dict(acceleration_body_m_s2=body[:3],angular_acceleration_rad_s2=body[3:],
                    relative_acceleration_m_s2=[liquid[i:i+2] for i in range(0,len(liquid),2)])

    def energy(self,velocity_body,rate):
        """Kinetic plus spring energy, useful for independent conservation checks."""
        v=vector(velocity_body,3,'Carrier velocity');w=vector(rate,3,'Body rate')
        result=.5*self.mass*dot(v,v)+.5*dot(w,mv(self.inertia,w))
        for mode in self.modes:
            r0=mode['attachment_m'];q=mode['displacement_m'];qd=mode['velocity_m_s']
            r=[r0[0],r0[1]+q[0],r0[2]+q[1]]
            old=[a+b for a,b in zip(v,cross(w,r0))]
            new=[a+b+c for a,b,c in zip(v,cross(w,r),[0.,*qd])]
            result+=.5*mode['mass_kg']*(dot(new,new)-dot(old,old)+mode['frequency_rad_s']**2*dot(q,q))
        return result

    def step(self,dt,position,velocity,attitude,rate,force_body,torque_body,gravity_inertial=(0.,0.,0.)):
        """RK4 for carrier position/attitude and all liquid coordinates together.

        Force/torque are body-fixed and gravity is spatially uniform over this
        interval. Returned position follows the frozen-mass reference point;
        use center_offset() to recover the actual assembly center of mass.
        """
        if type(dt) not in (int,float) or not math.isfinite(dt) or not 0<dt<=.020000001:
            raise ValueError('Slosh interval must be positive and at most 20 ms')
        gravity=vector(gravity_inertial,3,'Uniform gravity')
        y=vector(position,3,'Position')+vector(velocity,3,'Velocity')+quaternion(attitude)+vector(rate,3,'Angular velocity')
        for mode in self.modes:y+=mode['displacement_m']+mode['velocity_m_s']
        def derivative(state):
            q=quaternion(state[6:10]);w=state[10:13]
            coordinates=[(state[i:i+2],state[i+2:i+4]) for i in range(13,len(state),4)]
            a=self.acceleration(w,force_body,torque_body,coordinates)
            inertial=rotate(q,a['acceleration_body_m_s2'])
            result=state[3:6]+[x+g for x,g in zip(inertial,gravity)]+[.5*x for x in multiply(q,[0.,*w])]+a['angular_acceleration_rad_s2']
            for (_,qd),qdd in zip(coordinates,a['relative_acceleration_m_s2']):result+=qd+qdd
            return result
        def offset(state,k,h):return [x+h*v for x,v in zip(state,k)]
        k1=derivative(y);k2=derivative(offset(y,k1,dt/2));k3=derivative(offset(y,k2,dt/2));k4=derivative(offset(y,k3,dt))
        z=[x+dt*(a+2*b+2*c+d)/6 for x,a,b,c,d in zip(y,k1,k2,k3,k4)]
        if not all(math.isfinite(x) for x in z):raise ValueError('Nonfinite coupled slosh solution')
        q=quaternion(z[6:10])
        for mode,i in zip(self.modes,range(13,len(z),4)):
            mode['displacement_m']=z[i:i+2];mode['velocity_m_s']=z[i+2:i+4]
        return dict(position_m=z[:3],velocity_m_s=z[3:6],body_to_inertial=q,body_rate_rad_s=z[10:13])

    def center_offset(self):
        return [0.,*[sum(m['mass_kg']*m['displacement_m'][axis] for m in self.modes)/self.mass for axis in range(2)]]

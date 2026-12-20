"""Two-body probe capture/retraction with explicit compliant joint estimates.

NASA TN D-6854 printed p2 supplies the contact envelope. The stiffness,
damping, stroke, retraction speed and port geometry are engineering estimates.
Loads act on both vehicles; no position, velocity or attitude is overwritten.
"""
import copy,math
from reference_frames import rotate,inverse,vector
from rigid_body import cross,dot


def configuration():
    return dict(probe_body_m=[3.3,0.,0.],drogue_body_m=[-2.,0.,0.],
                probe_axis=[1.,0.,0.],drogue_axis=[-1.,0.,0.],
                probe_tangent=[0.,1.,0.],drogue_tangent=[0.,1.,0.],
                stiffness_n_m=100000.,damping_n_s_m=30000.,angular_stiffness_nm_rad=15000.,
                angular_damping_nm_s=20000.,capture_depth_m=.01,retraction_stroke_m=.3,
                retraction_rate_m_s=.03,hard_latch_position_m=.002,hard_latch_rate_m_s=.002,
                hard_latch_angle_rad=math.radians(.5),
                provenance='Estimated compliant six-degree joint, geometry, 0.3 m stroke at 0.03 m/s, and latch tolerances. Port tangent includes nominal mechanical clocking. NASA TN D-6854 p2 contact envelope; no capture funnel, latch stress, pressure seal, debris or historical qualification.')


def _norm(v):return math.hypot(*v)
def _add(a,b):return [x+y for x,y in zip(a,b)]
def _sub(a,b):return [x-y for x,y in zip(a,b)]
def _scale(v,a):return [a*x for x in v]


class DockingJoint:
    def __init__(self,config):
        if not isinstance(config,dict) or set(config)!=set(configuration()):raise ValueError('Complete docking geometry and response required')
        vectors={'probe_body_m','drogue_body_m','probe_axis','drogue_axis','probe_tangent','drogue_tangent'}
        for k in vectors:vector(config[k],3,k)
        for end in ('probe','drogue'):
            a=config[end+'_axis'];t=config[end+'_tangent']
            if abs(_norm(a)-1)>1e-10 or abs(_norm(t)-1)>1e-10 or abs(dot(a,t))>1e-10:raise ValueError('Orthonormal docking port frame required')
        for k in set(config)-vectors-{'provenance'}:
            x=config[k]
            if type(x) not in (float,int) or not math.isfinite(x) or x<=0:raise ValueError('Positive finite docking response required')
        if not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('Docking provenance required')
        self.config=copy.deepcopy(config);self.phase='open';self.stroke=0.;self.retract_requested=False
        self.events=[];self.last=None;self.fault=None;self.latch_available=[True]*12;self.ring_latches=[False]*12

    def command_retract(self,seconds):
        if self.phase!='captured':raise ValueError('Capture required before crew retraction')
        self.retract_requested=True;self.phase='retracting';self.events.append(dict(name='crew_retract',seconds=seconds))

    def release(self,seconds):
        if self.phase not in ('captured','hard_docked'):raise ValueError('Stable captured or docked state required for release')
        self.phase='released';self.ring_latches=[False]*12;self.events.append(dict(name='crew_release',seconds=seconds))

    def evaluate(self,a,b,dt):
        if self.fault:raise ValueError(self.fault)
        if type(dt) not in (int,float) or not math.isfinite(dt) or not 0<dt<=.0201:raise ValueError('Docking boundary at most 20 ms plus CPU rounding required')
        if abs(a.seconds-b.seconds)>1e-8:raise ValueError('Docking vehicles must share a physical epoch')
        c=self.config;rate=c['retraction_rate_m_s'] if self.phase=='retracting' and self.stroke<c['retraction_stroke_m'] else 0.
        stroke=min(c['retraction_stroke_m'],self.stroke+rate*dt/2)
        arm_a=rotate(a.body.attitude,_sub(c['probe_body_m'],_scale(c['probe_axis'],stroke)))
        arm_b=rotate(b.body.attitude,c['drogue_body_m'])
        wa=rotate(a.body.attitude,a.body.rate);wb=rotate(b.body.attitude,b.body.rate)
        na=rotate(a.body.attitude,c['probe_axis']);nb=rotate(b.body.attitude,c['drogue_axis'])
        ta=rotate(a.body.attitude,c['probe_tangent']);tb=rotate(b.body.attitude,c['drogue_tangent'])
        # Difference the COMs first to retain small contact geometry in orbit.
        gap=_add(_sub(b.position,a.position),_sub(arm_b,arm_a))
        va=_sub(_add(a.velocity,cross(wa,arm_a)),_scale(na,rate));vb=_add(b.velocity,cross(wb,arm_b))
        relative=_sub(vb,va);axial=dot(gap,na);lateral=_norm(_sub(gap,_scale(na,axial)))
        closing=-dot(relative,na);transverse=_norm(_add(relative,_scale(na,closing)))
        alignment=math.acos(max(-1.,min(1.,-dot(na,nb))))
        clocking=math.atan2(dot(cross(ta,tb),na),dot(ta,tb))
        if self.phase=='open' and axial<=c['capture_depth_m']:
            envelope=dict(closing=.1*.3048<=closing<=.3048,transverse=transverse<=.5*.3048,
                          angular_rate=_norm(_sub(wa,wb))<=math.radians(1),lateral=lateral<=.3048,
                          axis_alignment=alignment<=math.radians(10),clocking=abs(clocking)<=math.radians(10),
                          front_approach=axial>=-c['capture_depth_m'])
            if not all(envelope.values()):
                self.fault='Docking contact outside declared envelope';self.last=dict(contact_checks=envelope)
                raise ValueError(self.fault)
            self.phase='captured';self.events.append(dict(name='probe_capture',seconds=a.seconds,contact_checks=envelope))
        force=[0.]*3;ma=[0.]*3;mb=[0.]*3
        if self.phase in ('captured','retracting','hard_docked'):
            force=_add(_scale(gap,c['stiffness_n_m']),_scale(relative,c['damping_n_s_m']))
            orient=_add(cross(na,_scale(nb,-1)),_scale(na,clocking))
            couple=_add(_scale(orient,c['angular_stiffness_nm_rad']),_scale(_sub(wb,wa),c['angular_damping_nm_s']))
            # Distributed connector moment cancels the force pair's moment:
            # -gap x F + half(gap x F) + half(gap x F) == 0.
            balance=_scale(cross(gap,force),.5)
            ma=_add(_add(cross(arm_a,force),balance),couple)
            mb=_sub(_add(cross(arm_b,_scale(force,-1)),balance),couple)
            if self.phase=='retracting':
                self.stroke=min(c['retraction_stroke_m'],self.stroke+rate*dt)
                if self.stroke==c['retraction_stroke_m'] and _norm(gap)<c['hard_latch_position_m'] and _norm(relative)<c['hard_latch_rate_m_s'] and max(alignment,abs(clocking))<c['hard_latch_angle_rad']:
                    self.ring_latches=self.latch_available[:]
                    if all(self.ring_latches):
                        self.phase='hard_docked';self.events.append(dict(name='twelve_ring_latches_engaged',seconds=a.seconds))
        self.last=dict(axial_gap_m=axial,lateral_gap_m=lateral,closing_m_s=closing,transverse_m_s=transverse,
                       axis_error_rad=alignment,clocking_error_rad=clocking,
                       force_a_inertial_n=force,torque_a_inertial_nm=ma,torque_b_inertial_nm=mb,
                       internal_moment_residual_nm=_add(_add(cross(_sub(a.position,b.position),force),ma),mb))
        return ((force,rotate(inverse(a.body.attitude),ma)),(_scale(force,-1),rotate(inverse(b.body.attitude),mb)))

    def snapshot(self):
        return dict(phase=self.phase,stroke_m=self.stroke,ring_latches=self.ring_latches[:],events=copy.deepcopy(self.events),
                    last=copy.deepcopy(self.last),configuration=copy.deepcopy(self.config),fault=self.fault,
                    source='references/Apollo-docking-NASA-TN-D-6854.pdf',
                    source_sha256='83149e765137259e613ef63fa769cbe3ca46b516a817e5e93b78c147f0600d4a',
                    historical_flight_validated=False,pressure_seal_validated=False)

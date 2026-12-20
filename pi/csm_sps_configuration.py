"""Artemis source-nominal SPS interface with explicitly estimated bench hardware.

P40-P47 S40.2,3 defines SCAXIS=(cosP cosY, sinY, -sinP cosY).
XSCREF is a reference-matrix row and must not be used as the thrust vector.
"""
import hashlib,math
from pathlib import Path
from saturn_stage_control import engine_wrench

PITCH_BIAS=math.radians(-2.15)
YAW_BIAS=math.radians(.95)
THRUST=91188.544
EXHAUST_SPEED=3151.0396
# Published EIMP1SEC and ETDECAY: equivalent exponential response fit.
STARTUP_IMPULSE_NS=87074.6854
RISE_S=(THRUST-STARTUP_IMPULSE_NS)/THRUST
FALL_S=.640547


def configuration(fuel_kg=600.,oxidizer_kg=1200.,lever_m=3.):
    if type(lever_m) not in (int,float) or not math.isfinite(lever_m) or lever_m<=0:
        raise ValueError('Positive explicit SPS COM lever required')
    bias=[PITCH_BIAS,YAW_BIAS]
    force=[math.cos(PITCH_BIAS)*math.cos(YAW_BIAS),math.sin(YAW_BIAS),-math.sin(PITCH_BIAS)*math.cos(YAW_BIAS)]
    actuator=dict(time_constant_s=.08,rate_limit_rad_s=math.radians(5),angle_limit_rad=math.radians(6),initial_rad=0.,provenance='Engineering estimate: 80 ms lag, 5 deg/s rate, 6 deg travel')
    return dict(fuel_kg=fuel_kg,oxidizer_kg=oxidizer_kg,mixture_ratio=2.,thrust_n=THRUST,isp_s=EXHAUST_SPEED/9.80665,
                rise_s=RISE_S,fall_s=FALL_S,engine_to_body=[1,0,0,0],gimbal_bias_rad=bias,gimbal_order='RyRz',
                location_body_m=[-lever_m*x/force[0] for x in force],
                inertia_per_kg_m2=[[.1,0,0],[0,.1,0],[0,0,.1]],armed=True,
                provenance='Artemis FENG, 2VEXHUST, PBIAS and YBIAS; Apollo 17 EIMP1SEC/ETDECAY equivalent exponential rise/tail; estimated tanks, mixture 2 and fixed inertia. Estimated pivot places nominal thrust through fixed COM; not a mission survey.',
                tvc=dict(pitch_actuator=dict(actuator),yaw_actuator=dict(actuator),signs=[1,1],initial_counts=[0,0],
                         provenance='Positive DAC counts increase source trim angles; Ry(pitch) Rz(yaw) matches Artemis SCAXIS. Estimated actuator mechanics.'))


def provenance():
    p=Path(__file__).resolve().parent/'original/programs/Artemis072/P40-P47.agc'
    return dict(source=str(p.relative_to(Path(__file__).resolve().parent)).replace('\\','/'),sha256=hashlib.sha256(p.read_bytes()).hexdigest(),
                source_nominal=dict(thrust_n=THRUST,exhaust_speed_m_s=EXHAUST_SPEED,pitch_bias_deg=-2.15,yaw_bias_deg=.95,startup_impulse_ns=STARTUP_IMPULSE_NS,tail_equivalent_seconds=FALL_S),
                historical_calibration=False)

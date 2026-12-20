"""Conservative interval transport for independently sourced trajectory errors.

These are absolute component bounds, not covariance or statistical confidence.
They do not by themselves approve a flight-model error budget.
"""
import math


def nonnegative(value, name):
    if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
        raise ValueError('Finite nonnegative ' + name + ' required')
    return float(value)


def bounds3(values, name):
    if not isinstance(values, (list, tuple)) or len(values) != 3:
        raise ValueError('Three component bounds required: ' + name)
    return [nonnegative(v, name) for v in values]


def rotation(matrix):
    if not isinstance(matrix, (list, tuple)) or len(matrix) != 3:
        raise ValueError('3x3 rotation required')
    out = []
    for row in matrix:
        if not isinstance(row, (list, tuple)) or len(row) != 3:
            raise ValueError('3x3 rotation required')
        if any(type(v) not in (int, float) or not math.isfinite(v) for v in row):
            raise ValueError('Finite rotation entries required')
        out.append(list(map(float, row)))
    for i in range(3):
        for j in range(3):
            if abs(sum(out[i][k] * out[j][k] for k in range(3)) - int(i == j)) > 1e-10:
                raise ValueError('Orthonormal rotation required')
    a,b,c=out
    determinant=a[0]*(b[1]*c[2]-b[2]*c[1])-a[1]*(b[0]*c[2]-b[2]*c[0])+a[2]*(b[0]*c[1]-b[1]*c[0])
    if abs(determinant-1) > 1e-10:
        raise ValueError('Proper rotation required; reflection rejected')
    return out


def multiply(a,b):
    return [[sum(a[i][k]*b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def absolute_apply(a,b):
    return [sum(abs(x)*y for x,y in zip(row,b)) for row in a]


def rotating_to_inertial(position_bound_m, velocity_bound_m_s,
                         source_to_target, omega_source_rad_s):
    """Bound dp'=R dp and dv'=R(dv + omega cross dp).

    The affine origin cancels only when its position/velocity are exact. Caller
    must add origin, epoch, rate and orientation uncertainty separately. Position
    error contributes to inertial velocity; rotating velocity bounds alone is
    incorrect. Correlations are not assumed.
    """
    p=bounds3(position_bound_m,'position');v=bounds3(velocity_bound_m_s,'velocity')
    r=rotation(source_to_target)
    if not isinstance(omega_source_rad_s,(list,tuple)) or len(omega_source_rad_s)!=3 or any(type(x) not in (int,float) or not math.isfinite(x) for x in omega_source_rad_s):
        raise ValueError('Finite source-frame angular velocity required')
    x,y,z=omega_source_rad_s
    cross=[[0,-z,y],[z,0,-x],[-y,x,0]]
    transport=absolute_apply(multiply(r,cross),p)
    position=absolute_apply(r,p)
    velocity=[a+b for a,b in zip(absolute_apply(r,v),transport)]
    if not all(math.isfinite(x) for x in position+velocity+transport):
        raise ValueError('Uncertainty arithmetic overflow')
    return dict(position_m=position, velocity_m_s=velocity,
                velocity_transport_m_s=transport,
                model_error_budget_approved=False)


def sampling_bounds(*, time_error_s, interpolation_gap_s, speed_bound_m_s,
                    acceleration_bound_m_s2, jerk_bound_m_s3):
    """Scalar norm bounds for epoch error and linear interpolation.

    h² max|f''|/8 is the linear-interpolation bound. Acceleration bounds position
    interpolation, jerk bounds velocity interpolation. Derivative bounds must
    cover the entire relevant time interval, not merely endpoint samples.
    """
    dt=nonnegative(time_error_s,'time error');h=nonnegative(interpolation_gap_s,'interpolation gap')
    v=nonnegative(speed_bound_m_s,'speed');a=nonnegative(acceleration_bound_m_s2,'acceleration');j=nonnegative(jerk_bound_m_s3,'jerk')
    result=dict(position_epoch_m=v*dt+.5*a*dt*dt,
                velocity_epoch_m_s=a*dt+.5*j*dt*dt,
                position_interpolation_m=a*h*h/8,
                velocity_interpolation_m_s=j*h*h/8)
    if not all(math.isfinite(x) for x in result.values()):raise ValueError('Uncertainty arithmetic overflow')
    return result


def combine_budget(*, source, transcription, frame, timing, numerical, model,
                   quantity, provenance):
    """Conservative sum of explicit absolute allowances; no unknown default.

    Keep contributions visible. A returned number is a declared bound, not a
    historical pass, measured calibration, or a statistical confidence claim.
    """
    if not isinstance(quantity,str) or not quantity.strip() or not isinstance(provenance,str) or not provenance.strip():
        raise ValueError('Quantity and budget provenance required')
    contributions={k:nonnegative(v,k) for k,v in dict(source=source,transcription=transcription,frame=frame,timing=timing,numerical=numerical,model=model).items()}
    total=sum(contributions.values())
    if not math.isfinite(total):raise ValueError('Budget overflow')
    return dict(quantity=quantity,bound=total,contributions=contributions,provenance=provenance,historical_agreement_passed=None)

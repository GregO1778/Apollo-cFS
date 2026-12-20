"""Rigid wrench rotation and reference-point transfer; no source sign guesses."""
import math
from reference_uncertainty import rotation


def vector3(value):
    if not isinstance(value,(list,tuple)) or len(value)!=3 or any(type(x) not in (int,float) or not math.isfinite(x) for x in value):
        raise ValueError('Finite three-vector required')
    return list(value)


def transform_wrench(*, force_source_n, moment_source_nm,
                     reference_from_target_source_m, source_to_target):
    """Transfer a source-reference wrench to target origin and target axes.

    The displacement points FROM the target origin TO the source moment
    reference. Both force and moment are signed Cartesian vectors in a proper
    right-handed frame. Report coefficient conventions must be resolved first.
    """
    force=vector3(force_source_n);moment=vector3(moment_source_nm)
    arm=vector3(reference_from_target_source_m);r=rotation(source_to_target)
    translated=[moment[0]+arm[1]*force[2]-arm[2]*force[1],
                moment[1]+arm[2]*force[0]-arm[0]*force[2],
                moment[2]+arm[0]*force[1]-arm[1]*force[0]]
    result=dict(force_n=[sum(a*b for a,b in zip(row,force)) for row in r],
                moment_nm=[sum(a*b for a,b in zip(row,translated)) for row in r])
    if any(not math.isfinite(x) for v in result.values() for x in v):
        raise ValueError('Wrench transformation overflow')
    return result


def coefficient_wrench(*, coefficients, dynamic_pressure_pa, diameter_m,
                       cg_from_apex_source_m, source_to_vehicle):
    """D-4280 source body convention, then explicit vehicle rotation.

    +X points toward the escape rocket nose, +Z opposes positive normal force,
    +Y completes the right-handed frame. Axial drag is -X, side force is +Y.
    Moments are positive right-handed Cl/Cm/Cn. Static moments reference the
    theoretical CM apex. Figure 6 coefficients already use the rolled axes;
    caller supplies that source-to-vehicle rotation, never rolls them twice.
    """
    if not isinstance(coefficients,dict) or set(coefficients)!={'CA','CY','CN','Cl','Cm','Cn'}:
        raise ValueError('All six signed source coefficients required')
    if any(type(x) not in (int,float) or not math.isfinite(x) for x in coefficients.values()):
        raise ValueError('Finite source coefficients required')
    if type(dynamic_pressure_pa) not in (int,float) or not math.isfinite(dynamic_pressure_pa) or dynamic_pressure_pa<0:
        raise ValueError('Finite nonnegative dynamic pressure required')
    if type(diameter_m) not in (int,float) or not math.isfinite(diameter_m) or diameter_m<=0:
        raise ValueError('Positive finite reference diameter required')
    cg=vector3(cg_from_apex_source_m)
    scale=dynamic_pressure_pa*math.pi*diameter_m*diameter_m/4
    c=coefficients
    force=[-scale*c['CA'],scale*c['CY'],-scale*c['CN']]
    moment=[scale*diameter_m*c[k] for k in ('Cl','Cm','Cn')]
    return transform_wrench(force_source_n=force,moment_source_nm=moment,
                           reference_from_target_source_m=[-x for x in cg],
                           source_to_target=source_to_vehicle)

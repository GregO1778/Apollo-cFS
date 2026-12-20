"""Source-derived AS-512 J2 field in the mission's PACSS13 frame.

GFP P.J is the acceleration coefficient 3*J2/2, not the conventional J2.
The GR012 radial polynomial is P.J*(1-5*sin(latitude)**2)*(AE/r)**2.
P.AE belongs to this harmonic expansion, independently of the report ellipsoid.
"""
import re
import hashlib
from saturn_mission_reference import ROOT,mission,frames


def configuration(higher_harmonics=False):
    if type(higher_harmonics) is not bool:raise ValueError('Explicit harmonic selection required')
    data=mission()  # Verifies both archived constants and frame source hashes.
    text=(ROOT/'original/programs/AS512/GFP_DATA_PACK.lvdc').read_text()
    def constant(name):
        match=re.search(r'^P\.'+name+r'\s+EQU\s+\(([0-9.Ee+\-]+)\)',text,re.M)
        if not match:raise ValueError('Missing archived gravity constant '+name)
        return float(match.group(1))
    result=dict(j2=constant('J')/1.5,reference_radius_m=constant('AE'),
                axis_inertial=frames(data)._local([0.,0.,1.]),gravity_gradient_torque=False,
                provenance='GFP P.J/1.5 and P.AE, GR012 zonal acceleration; Earth pole transformed into source PACSS13. No trajectory fit. J3/J4, lunar/solar forces, and gravity-gradient torque not included in this reconstruction.')
    if higher_harmonics:
        source=ROOT/'references/NASA-CR-129008-RAGMOP.pdf'
        if hashlib.sha256(source.read_bytes()).hexdigest()!='bdff92250c52aef6e8692f44db696bbef4e1f0d019fb35fb55ee268a88699fda':
            raise ValueError('Published higher-harmonic source changed')
        # CR-129008 p3-19 positive potential U uses H=-P.H and D=P.D.
        # Our negative potential V=-U gives J3=2*H/5, J4=-8*D/35.
        result.update(j3=-2*constant('H')/5,j4=-8*constant('D')/35,
            provenance='NASA CR-129008 pp3-19/20, PDF36/37: J2=2*CJ/3, J3=2*H/5, J4=-8*DJ/35; H=-0.575e-5. Published potential mapped to PACSS13 Earth pole; no trajectory fit. Lunar/solar differential forces and gravity-gradient torque not included.')
    return result

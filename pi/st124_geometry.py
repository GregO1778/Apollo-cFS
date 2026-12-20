"""Ideal ST124-M3 pivot geometry; NASA TN D-2983, pp. 5, 7-9.

Platform-native axes differ from vehicle axes. From base to inner member the
rotations are outer Y (roll), middle X (yaw), inner Z (pitch). Mount, reference,
encoder polarity and zeros are caller data, not inferred Apollo calibration.
"""
import math
from reference_frames import quaternion,multiply,inverse,rotate,vector


class St124Geometry:
    def __init__(self,base_to_body,platform_to_inertial,encoder_signs,encoder_zero_rad):
        self.mount=quaternion(base_to_body);self.platform=quaternion(platform_to_inertial)
        self.signs=vector(encoder_signs,3,'Roll/pitch/yaw encoder polarities')
        if any(x not in (-1.,1.) for x in self.signs):raise ValueError('Encoder polarities must be +1 or -1')
        self.zeros=vector(encoder_zero_rad,3,'Roll/pitch/yaw encoder zeros')

    def angles(self,body_to_inertial):
        base=multiply(quaternion(body_to_inertial),self.mount)
        relative=multiply(inverse(base),self.platform)
        columns=[rotate(relative,v) for v in ([1,0,0],[0,1,0],[0,0,1])]
        middle=math.asin(max(-1.,min(1.,-columns[2][1])))
        if abs(middle)>math.pi/4+1e-12:raise ValueError('ST124-M3 middle pivot exceeds 45 degrees')
        outer=math.atan2(columns[2][0],columns[2][2])
        inner=math.atan2(columns[0][1],columns[1][1])
        return [s*x+z for s,x,z in zip(self.signs,(outer,inner,middle),self.zeros)]

"""Bound uncertainty in the measured 175 degree low-Mach pitch point."""
import math

def margin(escape,source):
    cfg=escape['configuration']['whole_vehicle_deployed']
    center=escape['mass_properties']['current']['center_body_m']
    x,_,z=[(a-b)/cfg['diameter_m'] for a,b in zip(cfg['reference_arm_body_m'],center)]
    i=source['angles'].index(175)
    if source['angles'][-1]!=175:raise ValueError('Unexpected sector')
    coeff=[]
    for name in ('CN','CA','Cm'):
        zero,scale,pixels=source['curves'][name]
        coeff.append((zero-pixels[i])/scale)
    if not any(row==[175]+coeff for row in cfg['low_mach_rows']):
        raise ValueError('Figure and trial disagree')
    cn,ca,cm=coeff
    nominal=cm-z*ca+x*cn
    scale=source['curves']['Cm'][1]
    uncertainty=8*math.fsum(abs(k)/source['curves'][name][1] for k,name in zip((x,-z,1),('CN','CA','Cm')))
    return dict(incidence_deg=175,nominal=nominal,interval=[nominal-uncertainty,nominal+uncertainty],
                cm_pixels_to_zero=nominal*scale,sign_resolved=abs(nominal)>uncertainty)

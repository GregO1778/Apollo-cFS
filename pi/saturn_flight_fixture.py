"""Explicit synthetic fixture for coupled Saturn mechanics, not flight data."""
import copy
from saturn_propulsion import bench_configuration
from saturn_control_acceptance import configuration as control
from saturn_flight import PARTS,STAGES


def configuration():
    c=control();fcc=c['fcc'];initial=copy.deepcopy(fcc['banks']['TEST'])
    for n in ('1','2','3'):fcc['banks'][n]=copy.deepcopy(initial)
    geometry={}
    for name in PARTS:
        x=12. if name=='payload' else -4. if name=='SII_AFT' else -10. if name.startswith('SIC_') else 0. if name.startswith('SII_') else 7.
        geometry[name]=dict(center_body_m=[x,0,0],inertia_per_kg_m2=[[1.,0,0],[0,2.,0],[0,0,2.]])
    engines={}
    for name,x in (('SIC',-14.),('SII',-4.),('SIVB',4.)):
        engines[name]=[]
        for i,(y,z) in enumerate([(0.,0.)] if name=='SIVB' else [(0.,0.),(2.,0.),(-2.,0.),(0.,2.),(0.,-2.)]):
            e=copy.deepcopy(c['engines'][0]);e['location_body_m']=[x,y,z]
            e['allocation']=[[y/4,1,0],[z/4,0,1]] if name=='SIVB' or i else [[0,0,0],[0,0,0]]
            engines[name].append(e)
    return dict(propulsion=bench_configuration(),geometry=geometry,fcc=fcc,selector_banks={1:'1',2:'2',3:'3'},engines=engines,
                initial_ladder_words=[0,0,0],position_m=[2000000.,0,0],velocity_m_s=[0,20.,0],body_to_inertial=[1,0,0,0],body_rate_rad_s=[0,0,0],
                mu_m3_s2=1.e9,radius_m=1.e6,gravity=None,
                releases={n:dict(retained_impulse_body_ns=[10.,0,0],application_point_body_m=[0,0,0]) for n in ('SIC','SII','SII_AFT')},
                provenance='Synthetic integration fixture: explicit tiny stages, weak gravity and nominal controller; no AS-512 calibration')

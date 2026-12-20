"""Small estimated escape-interface acceptance fixture; not a mission load."""
from saturn_flight_fixture import configuration as vehicle_configuration
from saturn_eds_rates import estimate

def configuration():
 c=vehicle_configuration();c['eds_rates']=estimate()
 c['tower']=dict(mass_kg=10.,release_delay_s=.05,automatic_crew_after_aft_release_s=None,provenance='Explicit small bench tower')
 for name,center in (('TOWER',12.),('CM_ESCAPE',10.)):
  c['geometry'][name]=dict(center_body_m=[center,0.,0.],inertia_per_kg_m2=[[1.,0.,0.],[0.,2.,0.],[0.,0.,2.]])
  c['releases'][name]=dict(retained_impulse_body_ns=[-1.,0.,0.],application_point_body_m=[10.,0.,0.])
 c['escape']=dict(cm_mass_kg=10.,motor_failed=False,motor_fuel_kg=1.,mass_flow_kg_s=2.,exhaust_m_s=100.,circuits={str(i):dict(powered=True,failed=False,delay_s=.03) for i in (1,2)},response=dict(threshold=.5,discharge_tau_s=.02,provenance='Estimated redundant firing stores'),provenance='Small physical bench, not flight escape calibration')
 return c

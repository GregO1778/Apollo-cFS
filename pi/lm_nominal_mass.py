"""Published nominal LM mass curves for separate descent/ascent benchmarks.

GSOP 1968 tables are interpolated as prescribed. RCS depletion is proportional
removal about its published full-load center, not a resolved liquid-flow model.
This data set is explicitly not Apollo 17 flight calibration.
"""
import math
from lm_control_data import MASS_POINTS,RCS_FUEL_KG,mass_properties,verify_source
from rigid_body import parallel_axis,physical_inertia

class NominalLmMass:
 description='1968 parabolic main-propellant curves; proportional RCS removal'
 def __init__(self,config,stage,retained_dry_mass):
  if not isinstance(config,dict) or set(config)!={'source_dataset','vehicle_stage'} or config['source_dataset']!='mit-lm-1968' or config['vehicle_stage'] not in MASS_POINTS:
   raise ValueError('Explicit MIT nominal data set and vehicle stage required')
  if stage is not None:raise ValueError('Nominal table profile describes one stage configuration; coupled separation requires component geometry')
  verify_source();self.stage=config['vehicle_stage'];self.geometry={}
  points=MASS_POINTS[self.stage];self.capacity=points[-1][1]-points[0][1]
  self.dry=points[0][1]-RCS_FUEL_KG
  if abs(retained_dry_mass-self.dry)>1e-8:raise ValueError('Dry mass differs from published nominal configuration')
 def state(self,fuel,rcs_fuel,stage_fuel,attached):
  for value,limit in ((fuel,self.capacity),(rcs_fuel,RCS_FUEL_KG),(stage_fuel,0)):
   if type(value) not in (int,float) or not math.isfinite(value) or not 0<=value<=limit+1e-9:raise ValueError('Propellant outside nominal mass table')
  if type(attached) is not bool or attached:raise ValueError('Nominal single-configuration profile cannot attach another stage')
  p=mass_properties(self.stage,min(1.,fuel/self.capacity))
  removed=RCS_FUEL_KG-rcs_fuel;mass=p['mass_kg']-removed
  center=[(p['mass_kg']*x-removed*y)/mass for x,y in zip(p['com_station_m'],[7.1018,0,0])]
  rcs_inertia=[[367.4,0,0],[0,35.1,33.0],[0,33.0,332.3]]
  before=parallel_axis(p['mass_kg'],p['com_station_m'])
  removed_offset=parallel_axis(removed,[7.1018,0,0]);after=parallel_axis(mass,center)
  inertia=[[p['inertia_kg_m2'][i][j]+before[i][j]-removed_offset[i][j]-removed/RCS_FUEL_KG*rcs_inertia[i][j]-after[i][j] for j in range(3)] for i in range(3)]
  inertia=physical_inertia(inertia)
  body=dict(mass_kg=mass,center_body_m=center,inertia_kg_m2=inertia)
  return dict(**body,retained=body.copy(),released=None,attached=False,
              source_sha256=p['source_sha256'],apollo17_calibrated=False,
              rcs_depletion_model='proportional removal at full-load RCS center; liquid redistribution not modeled')
 def assembly(self,fuel,rcs_fuel,stage_fuel,attached):
  return self.state(fuel,rcs_fuel,stage_fuel,attached)['inertia_kg_m2']
 def components(self,fuel,rcs_fuel,stage_fuel):
  return self.assembly(fuel,rcs_fuel,stage_fuel,False),[[0.]*3 for _ in range(3)]

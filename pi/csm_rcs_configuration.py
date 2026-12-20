"""Functional 16-jet SM layout derived from Artemis jet-selection tables.

PYTABLE/RTABLE/YZTABLE identify signs and wire pairs. Supplied radius/axial
station and jet performance are engineering inputs; this ideal orthogonal
layout does not assert surveyed Apollo 17 mount/cant geometry.
"""
import math
from pathlib import Path
import hashlib

SOURCE=Path(__file__).resolve().parent/'original/programs/Artemis072/JET_SELECTION_LOGIC.agc'
QUAD_SOURCE=SOURCE.with_name('RCS-CSM_DAP_EXECUTIVE_PROGRAMS.agc')
QUAD_ROLL_RAD=-660*2*math.pi/32768

def service_module_jets(radius_m,axial_station_m,thrust_n,isp_s,response_s,quad_roll_rad=QUAD_ROLL_RAD):
 for name,x in [('radius',radius_m),('station',axial_station_m),('thrust',thrust_n),('isp',isp_s),('response',response_s)]:
  if type(x) not in (int,float) or not math.isfinite(x) or name in ('radius','thrust','isp') and x<=0 or name=='response' and x<0:raise ValueError('Invalid SM RCS '+name)
 if type(quad_roll_rad) not in (int,float) or not math.isfinite(quad_roll_rad):raise ValueError('Finite quad roll required')
 r=radius_m;x=axial_station_m
 layout={5:[([x,0,r],[1,0,0]),([x,0,r],[-1,0,0]),([x,0,-r],[-1,0,0]),([x,0,-r],[1,0,0]),
            ([x,-r,0],[1,0,0]),([x,-r,0],[-1,0,0]),([x,r,0],[-1,0,0]),([x,r,0],[1,0,0])],
         6:[([x,r,0],[0,0,1]),([x,r,0],[0,0,-1]),([x,-r,0],[0,0,-1]),([x,-r,0],[0,0,1]),
            ([x,0,-r],[0,1,0]),([x,0,-r],[0,-1,0]),([x,0,r],[0,-1,0]),([x,0,r],[0,1,0])]}
 def body(v):
  c=math.cos(quad_roll_rad);s=math.sin(quad_roll_rad)
  return [v[0],c*v[1]-s*v[2],s*v[1]+c*v[2]]
 return [dict(name=f'SM-CH{channel}-B{bit}',channel=channel,bit=bit,direction_body=body(direction),location_body_m=body(location),thrust_n=thrust_n,isp_s=isp_s,time_constant_s=response_s) for channel,rows in layout.items() for bit,(location,direction) in enumerate(rows,1)]

def provenance():
 return dict(source=SOURCE.relative_to(Path(__file__).resolve().parent).as_posix(),sha256=hashlib.sha256(SOURCE.read_bytes()).hexdigest(),quad_source=QUAD_SOURCE.name,quad_sha256=hashlib.sha256(QUAD_SOURCE.read_bytes()).hexdigest(),quad_roll_rad=QUAD_ROLL_RAD,derived='Wire signs/pairs from PYTABLE, RTABLE and YZTABLE; channel5 axial and channel6 lateral jets; quad-to-body roll is minus QUADANGL because AMGB uses CDUX minus QUADANGL',estimated='Orthogonal quad mounts, zero individual jet cant and supplied performance; not measured mission geometry')

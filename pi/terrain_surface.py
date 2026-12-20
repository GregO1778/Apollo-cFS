"""Explicit local triangle terrain shared by contact and radar.

Vertices are Moon-centered surface-fixed meters at elapsed time zero. Winding
must point outward. This is supplied geometry, not Apollo terrain calibration.
Ray barycentrics follow Moller/Trumbore (1997), doi:10.1080/10867651.1997.10487468.
"""
import copy,hashlib,json,math
from reference_frames import vector,rotate,inverse,advance
from rigid_body import cross,dot

def sub(a,b):return [x-y for x,y in zip(a,b)]

class TerrainSurface:
 def __init__(self,config,rotation):
  keys={'vertices_m','triangles','reflectivity','minimum_radar_reflectivity','provenance'}
  if not isinstance(config,dict) or set(config)!=keys:raise ValueError('Complete terrain mesh and provenance required')
  if not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('Terrain provenance required')
  vertices=config['vertices_m'];triangles=config['triangles'];refl=config['reflectivity']
  if not isinstance(vertices,list) or not 3<=len(vertices)<=4096:raise ValueError('Terrain requires 3 to 4096 vertices')
  self.vertices=[vector(v,3,'Terrain vertex') for v in vertices]
  if any(not 1e6<math.hypot(*v)<3e6 for v in self.vertices):raise ValueError('Terrain vertex outside lunar envelope')
  if not isinstance(triangles,list) or not 1<=len(triangles)<=4096:raise ValueError('Terrain requires 1 to 4096 triangles')
  if not isinstance(refl,list) or len(refl)!=len(triangles):raise ValueError('One reflectivity per terrain triangle required')
  for v in refl+[config['minimum_radar_reflectivity']]:
   if type(v) not in (int,float) or not math.isfinite(v) or not 0<=v<=1:raise ValueError('Terrain reflectivity must be between zero and one')
  self.rotation=vector(rotation,3,'Terrain rotation')
  if math.hypot(*self.rotation)>1:raise ValueError('Terrain rotation exceeds bench envelope')
  self.faces=[];seen=set()
  for indices,reflectivity in zip(triangles,refl):
   if not isinstance(indices,list) or len(indices)!=3 or any(type(i) is not int or not 0<=i<len(vertices) for i in indices) or len(set(indices))!=3:raise ValueError('Three distinct valid triangle indices required')
   key=tuple(sorted(indices))
   if key in seen:raise ValueError('Duplicate terrain triangle')
   seen.add(key);a,b,c=[self.vertices[i] for i in indices];e1=sub(b,a);e2=sub(c,a);n=cross(e1,e2);area=math.hypot(*n)
   if not area or area<=1e-12*math.hypot(*e1)*math.hypot(*e2):raise ValueError('Degenerate terrain triangle')
   n=[x/area for x in n]
   if dot(n,a)<=0:raise ValueError('Terrain winding must point outward')
   self.faces.append((a,e1,e2,n,reflectivity))
  self.config=copy.deepcopy(config)
  self.digest=hashlib.sha256(json.dumps(config,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()
 def orientation(self,elapsed):
  if type(elapsed) not in (int,float) or not math.isfinite(elapsed) or elapsed<0:raise ValueError('Finite nonnegative terrain time required')
  return advance([1,0,0,0],self.rotation,elapsed)
 def ray(self,position,direction,elapsed):
  q=self.orientation(elapsed);p=rotate(inverse(q),vector(position,3,'Terrain ray origin'))
  d=vector(direction,3,'Terrain ray direction');norm=math.hypot(*d)
  if not norm:raise ValueError('Nonzero terrain ray required')
  d=rotate(inverse(q),[x/norm for x in d]);best=None
  for i,(a,e1,e2,n,refl) in enumerate(self.faces):
   h=cross(d,e2);det=dot(e1,h)
   if abs(det)<=1e-12*math.hypot(*e1)*math.hypot(*e2):continue
   offset=sub(p,a);u=dot(offset,h)/det
   if u < -1e-10 or u>1+1e-10:continue
   z=cross(offset,e1);v=dot(d,z)/det
   if v < -1e-10 or u+v>1+1e-10:continue
   distance=dot(e2,z)/det
   if distance<0 or best is not None and distance>=best['distance_m']:continue
   point=rotate(q,[p[j]+distance*d[j] for j in range(3)])
   best=dict(distance_m=distance,point_m=point,normal=rotate(q,n),velocity_m_s=cross(self.rotation,point),triangle=i,reflectivity=refl,radar_return=refl>0 and refl>=self.config['minimum_radar_reflectivity'])
  return best
 def contact(self,point,elapsed):
  """Signed plane clearance at the orthogonal projection within a mesh face.

  No sphere fallback outside the supplied patch: missing coverage is an error.
  Smooth foot/edge collision and deformable soil are separate requirements.
  """
  q=self.orientation(elapsed);p=rotate(inverse(q),vector(point,3,'Terrain contact point'));best=None
  for i,(a,e1,e2,n,refl) in enumerate(self.faces):
   offset=sub(p,a);height=dot(offset,n);projected=[offset[j]-height*n[j] for j in range(3)]
   aa=dot(e1,e1);ab=dot(e1,e2);bb=dot(e2,e2);det=aa*bb-ab*ab
   if det<=0:raise ValueError('Ill-conditioned terrain face')
   v1=dot(projected,e1);v2=dot(projected,e2);u=(v1*bb-v2*ab)/det;v=(v2*aa-v1*ab)/det
   if u < -1e-10 or v < -1e-10 or u+v>1+1e-10:continue
   if best is not None and abs(height)>=abs(best['clearance_m']):continue
   ground=rotate(q,[p[j]-height*n[j] for j in range(3)])
   best=dict(clearance_m=height,normal=rotate(q,n),point_m=ground,velocity_m_s=cross(self.rotation,ground),triangle=i)
  if best is None:raise ValueError('Contact lies outside supplied terrain coverage')
  return best
 def snapshot(self):
  return dict(model='rotating supplied triangle terrain; local coverage',sha256=self.digest,triangles=len(self.faces),provenance=self.config['provenance'],surface_rotation_rad_s=self.rotation[:],flight_calibration_verified=False,reflectivity_model='explicit scalar threshold; not calibrated radar cross section')

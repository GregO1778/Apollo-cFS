"""Original P51 with ideal marks tied to the continuously simulated body.

Angles are planned before DSKY entry against the isolated manual-rate plant,
then checked against actual mark-time geometry. No navigation memory writes.
"""
import copy,math
from lm_star_alignment import STARS
from reference_frames import rotate,inverse
from agc_state_units import decode_arithmetic

def initialize(s,p,initial,state):
 def keys(text):
  for c in text:s.key({'V':'VERB','N':'NOUN','E':'ENTER','R':'RSET','P':'PROCEED'}.get(c,c))
  s.advance(3)
 # PROCEED is the separate channel 032 contact, not a channel-015 key.
 def proceed():
  s.command('LM','input',0o32,0o57777);s.advance(.2);s.command('LM','input',0o32,0o77777);s.advance(.1);s.advance(3)
 words=initial['initialization']['final_computers']['LM']['state']['pgns_initialization']['reference_matrix']
 reference=[[decode_arithmetic(words[6*i+2*j:6*i+2*j+2],2) for j in range(3)] for i in range(3)]
 start=s.sequence;before=p.snapshot();s.command('LM','input',0o30,(state('LM')['channel30']|0o14|0o1000)&~0o20400);s.advance(110)
 keys('RV37E51E');proceed();marks=[]
 for number,catalog in STARS:
  keys(f'V21N71E{0o700+number:05o}E');proceed()
  star=[sum(reference[i][j]*catalog[j] for j in range(3)) for i in range(3)]
  prediction=copy.deepcopy(p);predicted=[]
  # Angle entry (21 keys plus 3 s wait), then PROCEED (3.3 s).
  for i in range(660):
   prediction.recover_guidance_sensors(.02)
   if i in (629,659):predicted.append(prediction.attitude[:])
  sx=rotate(inverse(predicted[0]),star);sy=rotate(inverse(predicted[1]),star)
  az=round(math.degrees(math.atan2(sy[1],sy[2]))*100);el=round(math.degrees(math.atan2(sx[0],sx[1]*math.sin(az*math.pi/18000)+sx[2]*math.cos(az*math.pi/18000)))*100)
  planned_at=p.elapsed;keys(f'V24N87E{az:+06d}E{el:+06d}E');proceed()
  for index,value in enumerate((4,8)):
   actual=rotate(inverse(p.attitude),star);angle=math.degrees(math.atan2(actual[0],actual[1]*math.sin(az*math.pi/18000)+actual[2]*math.cos(az*math.pi/18000))) if index==0 else math.degrees(math.atan2(actual[1],actual[2]))
   entered=(el,az)[index]/100;error=abs((entered-angle+180)%360-180)
   lm=state('LM');cdu=lm.get('cdu',lm.get('sensors',{}).get('cdu'))
   row=dict(azimuth_degrees=az/100,elevation_degrees=el/100,cdu=cdu,stable_to_world=p.stable[:],star=number,axis=index,planned_at=planned_at,seconds=p.elapsed,sequence=s.sequence,body_to_world=p.attitude[:],catalog=list(catalog),reference_vector=star,entered_degrees=entered,actual_degrees=angle,error_degrees=error)
   marks.append(row)
   if error>.005001:raise ValueError('Optical mark differs from actual body geometry: '+str(row))
   s.command('LM','input',0o16,value);s.advance(.5);s.command('LM','input',0o16,0);s.advance(.1)
  proceed();s.advance(10)
 proceed();aligned=copy.deepcopy(state('LM'));keys('V37E00E')
 actual=aligned['pgns_initialization']['reference_matrix'];matrix=[[decode_arithmetic(actual[6*i+2*j:6*i+2*j+2],2) for j in range(3)] for i in range(3)];error=max(abs(matrix[i][j]-reference[i][j]) for i in range(3) for j in range(3))
 if not aligned['pgns_initialization']['reference_matrix_valid'] or error>.001:raise ValueError('Original cold P51 did not reconstruct the physical reference: '+str(dict(matrix=matrix,reference=reference,error=error,state=aligned)))
 return dict(passed=True,start_sequence=start,completed_sequence=s.sequence,marks=marks,expected_reference=reference,reference_words=actual,reference_error=error,before=before,after=p.snapshot(),source='Ideal catalog-consistent optical marks with actual physical CDU orientation; engineering model')

from pathlib import Path
import sys,copy,unittest,math
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'outputs/apollo-flight-lab'))
from escape_numerical_resolution import assess
class ResolutionTests(unittest.TestCase):
 def cases(self):
  result=[]
  for h in (.0004,.0002,.0001):
   rows=[dict(seconds=t,position=[t+h,0.,0.],velocity=[1+h,0.,0.],rate=[h,0.,0.],attitude=[math.cos(h/2),math.sin(h/2),0.,0.]) for t in (.02,.04,.06)]
   result.append(dict(configuration={'escape':{'integration_step_s':h,'mass':10}},run=dict(rows=rows,plant=dict(escape={'release_seconds':0.},releases=[{'seconds':0.,'mass':10}],released_bodies=[dict(name='CM_ESCAPE',impact={'seconds':.07+h})]),mission={'passed':False},sources_unchanged=True,source_sha256={'model':'fixed'})))
  return result
 def limits(self):return dict(position_m=.001,velocity_m_s=.001,rate_rad_s=.001,attitude_rad=.001,impact_time_s=.001)
 def test_numerical_pass_is_not_mission_success(self):
  r=assess(self.cases(),self.limits());self.assertTrue(r['numerical_resolution_passed']);self.assertFalse(r['mission_passed'])
 def test_changed_release_rejected(self):
  c=self.cases();c[-1]['run']['plant']['releases'][0]['mass']=11;self.assertFalse(assess(c,self.limits())['numerical_resolution_passed'])
 def test_changed_physics_and_source_rejected(self):
  for field in ('physics','source'):
   c=self.cases()
   if field=='physics':c[-1]['configuration']['escape']['mass']=11
   else:c[-1]['run']['source_sha256']['model']='other'
   self.assertFalse(assess(c,self.limits())['numerical_resolution_passed'])
 def test_nonconvergent_response_rejected(self):
  c=self.cases();c[-1]['run']['rows'][1]['rate']=[.1,0.,0.];self.assertFalse(assess(c,self.limits())['numerical_resolution_passed'])
 def test_nan_and_clock_mismatch_rejected(self):
  for field in ('nan','clock'):
   c=self.cases()
   if field=='nan':c[-1]['run']['rows'][1]['position'][0]=float('nan')
   else:c[-1]['run']['rows'][1]['seconds']+=.0001
   with self.assertRaises(ValueError):assess(c,self.limits())
 def test_truncated_trajectory_rejected(self):
  c=self.cases();c[-1]['run']['rows'].pop()
  with self.assertRaises(ValueError):assess(c,self.limits())
 def test_antipodal_quaternions_are_same_attitude(self):
  c=self.cases()
  for r in c[-1]['run']['rows']:r['attitude']=[-x for x in r['attitude']]
  self.assertTrue(assess(c,self.limits())['numerical_resolution_passed'])
 def test_unmet_limit_fails(self):
  limits=self.limits();limits['rate_rad_s']=1e-8;self.assertFalse(assess(self.cases(),limits)['numerical_resolution_passed'])
 def test_configuration_file_link(self):
  import tempfile,json,hashlib
  from escape_numerical_resolution import assess_files
  with tempfile.TemporaryDirectory() as directory:
   pairs=[]
   for i,c in enumerate(self.cases()):
    config=Path(directory)/f'{i}-config.json';run=Path(directory)/f'{i}-run.json'
    raw=json.dumps(c['configuration']).encode();config.write_bytes(raw)
    c['run']['configuration_sha256']=hashlib.sha256(raw).hexdigest();run.write_text(json.dumps(c['run']));pairs.append((config,run))
   self.assertTrue(assess_files(pairs,self.limits())['numerical_resolution_passed'])
   pairs[-1][0].write_text('{}')
   with self.assertRaises(ValueError):assess_files(pairs,self.limits())

if __name__=='__main__':unittest.main()

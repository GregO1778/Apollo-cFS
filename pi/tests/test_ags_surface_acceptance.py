import copy,gzip,hashlib,json,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
from run_ags_surface_acceptance import canonical_digest,summarize,compare,run

class SurfaceAcceptanceTests(unittest.TestCase):
 def record(self):return dict(initial=dict(initialization={'native_layout':1},passed=True),micro_sha256='container',micro_content_sha256='content',original={'mode':0},physical={'mass':3466.7})
 def result(self):return dict(passed=True,canonical_sha256='a',micro_content_sha256='b')
 def transport(self):return dict(passed=True,runtime_unchanged=True,build_modules_unchanged=True,diagnostics=dict(commands_sent=123,commands_confirmed=123,recent_failures=[]))
 def test_canonical_exemption_is_limited_and_nonmutating(self):
  a=self.record();before=copy.deepcopy(a);b=copy.deepcopy(a);b['initial']['initialization']={'cfs_layout':2};b['micro_sha256']='other container'
  self.assertEqual(canonical_digest(a),canonical_digest(b));self.assertEqual(a,before)
  for path,value in [(('initial','passed'),False),(('original','mode'),1),(('physical','mass'),3466.8)]:
   c=copy.deepcopy(b);c[path[0]][path[1]]=value;self.assertNotEqual(canonical_digest(a),canonical_digest(c))
 def test_decompressed_digest_is_checked_against_actual_bytes(self):
  with tempfile.TemporaryDirectory() as folder:
   p=Path(folder)/'micro.gz';data=b'physical evidence\n'
   with gzip.open(p,'wb') as f:f.write(data)
   r=self.record();r['micro_content_sha256']=hashlib.sha256(data).hexdigest()
   with patch('run_ags_surface_acceptance.review',return_value={'passed':True}):
    self.assertTrue(summarize(r,p)['passed']);r['micro_content_sha256']='forged';self.assertFalse(summarize(r,p)['passed'])
 def test_both_audits_exact_comparison_and_transport_are_required(self):
  self.assertTrue(compare(self.result(),self.result(),self.transport())['passed'])
  for field in ('passed','canonical_sha256','micro_content_sha256'):
   bad=self.result();bad[field]=False if field=='passed' else 'different'
   self.assertFalse(compare(self.result(),bad,self.transport())['passed'])
  for field in ('passed','runtime_unchanged','build_modules_unchanged'):
   t=self.transport();t[field]=False;self.assertFalse(compare(self.result(),self.result(),t)['passed'])
  for key,value in [('commands_sent',0),('commands_sent',True),('commands_confirmed',122),('recent_failures',['failure'])]:
   t=self.transport();t['diagnostics'][key]=value;self.assertFalse(compare(self.result(),self.result(),t)['passed'])
 def test_saved_comparison_never_overwrites_existing_evidence(self):
  with tempfile.TemporaryDirectory() as folder:
   with self.assertRaises(FileExistsError):run(folder)
   with self.assertRaises(ValueError):run(Path(folder)/'new',cfs_reference=folder)

if __name__=='__main__':unittest.main()

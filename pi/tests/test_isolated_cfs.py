import json,subprocess,unittest
from contextlib import ExitStack
from unittest.mock import Mock,patch
import isolated_cfs as module

class IsolationTests(unittest.TestCase):
 def setUp(self):
  self.stack=ExitStack();self.addCleanup(self.stack.close)
  self.stack.enter_context(patch.object(module.sys,'platform','linux'))
  self.stack.enter_context(patch.object(module.shutil,'which',return_value='/usr/bin/unshare'))
  self.stack.enter_context(patch.object(module.os,'getuid',return_value=1000,create=True))
  self.stack.enter_context(patch.object(module.os,'getgid',return_value=1000,create=True))
  self.links=self.stack.enter_context(patch.object(module.os,'readlink',side_effect=lambda p:'ipc:[1]' if p.endswith('/ipc') else 'user:[2]'))
  self.result=Mock(returncode=0,stdout=json.dumps(dict(ipc='ipc:[3]',user='user:[4]',uid=1000,gid=1000)),stderr='')
  self.run=self.stack.enter_context(patch.object(module.subprocess,'run',return_value=self.result))
 def test_successful_probe_preserves_identity_and_network(self):
  isolation=module.DiagnosticIsolation()
  command=isolation.command(['./core-cpu1'])
  self.assertEqual(command,['/usr/bin/unshare','--user','--map-current-user','--ipc','--','./core-cpu1'])
 def test_unsupported_platform_does_not_launch(self):
  with patch.object(module.sys,'platform','win32'):
   with self.assertRaisesRegex(RuntimeError,'require Linux'):module.DiagnosticIsolation()
  self.run.assert_not_called()
 def test_missing_launcher_does_not_fall_back(self):
  with patch.object(module.shutil,'which',return_value=None):
   with self.assertRaisesRegex(RuntimeError,'unshare'):module.DiagnosticIsolation()
  self.run.assert_not_called()
 def test_denied_namespace_reports_reason(self):
  self.result.returncode=1;self.result.stderr='Operation not permitted'
  with self.assertRaisesRegex(RuntimeError,'Operation not permitted'):module.DiagnosticIsolation()
 def test_probe_timeout_is_bounded_and_explicit(self):
  self.run.side_effect=subprocess.TimeoutExpired('unshare',10)
  with self.assertRaisesRegex(RuntimeError,'no diagnostic started'):module.DiagnosticIsolation()
 def test_same_namespace_or_changed_identity_is_rejected(self):
  for changes in ({'ipc':'ipc:[1]'},{'user':'user:[2]'},{'uid':0},{'gid':0},{'uid':1000.0},{'ipc':['bad']}):
   self.result.stdout=json.dumps({**dict(ipc='ipc:[3]',user='user:[4]',uid=1000,gid=1000),**changes})
   with self.assertRaises(RuntimeError):module.DiagnosticIsolation()
 def test_malformed_probe_is_rejected(self):
  for value in ('garbled','[]','null','{}'):
   self.result.stdout=value
   with self.assertRaises(RuntimeError):module.DiagnosticIsolation()
 def test_actual_process_namespace_is_checked(self):
  isolation=module.DiagnosticIsolation();p=Mock(pid=123);p.poll.return_value=None
  with self.assertRaisesRegex(RuntimeError,'not in private'):isolation.evidence(p)
  self.links.side_effect=lambda path:'ipc:[5]' if path.endswith('/ipc') else 'user:[6]'
  evidence=isolation.evidence(p)
  self.assertEqual(evidence['pid'],123);self.assertFalse(evidence['reset_memory_persists_after_exit'])
  self.assertFalse(evidence['host_segments_removed'])
 def test_exited_process_cannot_supply_isolation_evidence(self):
  isolation=module.DiagnosticIsolation();p=Mock();p.poll.return_value=1
  with self.assertRaisesRegex(RuntimeError,'exited'):isolation.evidence(p)
 def test_launcher_owns_core_without_fork_or_shell(self):
  isolation=module.DiagnosticIsolation();log=Mock()
  with patch.object(module.subprocess,'Popen') as start:
   p=isolation.start('/tmp/test-core',log)
   self.assertIs(p,start.return_value)
   args,kw=start.call_args
   self.assertNotIn('--fork',args[0]);self.assertNotIn('shell',kw)
   self.assertEqual(args[0][-1],'./core-cpu1');self.assertIs(kw['stdout'],log)

if __name__=='__main__':unittest.main()

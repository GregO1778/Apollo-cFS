import json,tempfile,unittest,io
import urllib.error
import cfs_browser_acceptance as browser
from pathlib import Path
from unittest.mock import Mock,patch
import supervised_console_acceptance as module

class SupervisedAcceptanceTests(unittest.TestCase):
 def test_preconnected_mode_rejects_used_or_unpaused_fleet(self):
  base=dict(connected=True,all_computers_paused=True,computers={str(i):dict(cycles=0) for i in range(4)},revision=1,session_id='test',seconds=0)
  for changes in ({'connected':False},{'all_computers_paused':False},{'computers':{}},{'computers':{str(i):dict(cycles=1) for i in range(4)}}):
   initial=io.BytesIO(json.dumps({**base,**changes}).encode())
   with patch.object(browser.urllib.request,'urlopen',side_effect=[initial,urllib.error.URLError('pause unavailable')]):
    report=browser.run('http://127.0.0.1:8095',already_connected=True)
   self.assertFalse(report['passed']);self.assertIn('fresh paused',report['error'])
 def test_existing_evidence_is_never_overwritten(self):
  with tempfile.TemporaryDirectory() as directory, patch.object(module.subprocess,'Popen') as start:
   with self.assertRaises(FileExistsError):module.accept(directory,directory)
   start.assert_not_called()
 def test_start_failure_preserves_failure_and_cleanup_diagnostics(self):
  with tempfile.TemporaryDirectory() as directory, patch.object(module.subprocess,'Popen',side_effect=OSError('launch denied')):
   output=Path(directory)/'run';r=module.accept(directory,output)
   self.assertFalse(r['passed']);self.assertEqual(r['error'],'launch denied')
   self.assertEqual(json.loads((output/'result.json').read_text())['error'],'launch denied')
 def test_execution_failure_is_not_hidden_by_successful_shutdown(self):
  with tempfile.TemporaryDirectory() as directory:
   output=Path(directory)/'run';child=Mock(returncode=0);child.poll.return_value=None
   def start(*args,**kwargs):
    service=output/'service';service.mkdir()
    (service/'status.json').write_text(json.dumps(dict(status='ready',core_pid=99999999,browser_pid=99999998)))
    return child
   def wait(**kwargs):
    (output/'service/status.json').write_text(json.dumps(dict(status='stopped',core_pid=99999999,browser_pid=99999998)))
   child.wait.side_effect=wait
   with patch.object(module.subprocess,'Popen',side_effect=start),patch.object(module,'run',return_value={'passed':False}):
    report=module.accept(directory,output)
   self.assertFalse(report['passed']);self.assertIn('execution acceptance failed',report['error'])
   child.terminate.assert_called_once();child.wait.assert_called_once_with(timeout=45)
if __name__=='__main__':unittest.main()

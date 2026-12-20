import atexit,unittest
from unittest.mock import Mock
from original_runtime import OriginalSession

class WorkerShutdownTests(unittest.TestCase):
 def session(self,alive):
  s=OriginalSession();atexit.unregister(s.close)
  p=Mock();p.is_alive.side_effect=alive
  pipe=Mock();s.process=p;s.pipe=pipe;s.program='FP8'
  return s,p,pipe
 def test_normal_exit_releases_resources_without_signals(self):
  s,p,pipe=self.session([False,False,False]);s.close()
  p.terminate.assert_not_called();p.kill.assert_not_called()
  p.close.assert_called_once();pipe.close.assert_called_once()
  self.assertIsNone(s.process);self.assertIsNone(s.pipe);self.assertIsNone(s.program)
  s.close();p.close.assert_called_once()
 def test_termination_exit_does_not_require_kill(self):
  s,p,pipe=self.session([True,False,False]);s.close()
  p.terminate.assert_called_once();p.kill.assert_not_called();p.close.assert_called_once()
 def test_delayed_termination_escalates_before_releasing_handle(self):
  s,p,pipe=self.session([True,True,False]);s.close()
  p.terminate.assert_called_once();p.kill.assert_called_once();p.close.assert_called_once()
  self.assertEqual(p.join.call_count,3);self.assertIsNone(s.process)
 def test_surviving_worker_is_retained_for_cleanup_retry(self):
  s,p,pipe=self.session([True,True,True])
  with self.assertRaisesRegex(ValueError,'shutdown is incomplete'):s.close()
  p.close.assert_not_called();pipe.close.assert_not_called()
  self.assertIs(s.process,p);self.assertIs(s.pipe,pipe);self.assertEqual(s.program,'FP8')
  p.is_alive.side_effect=[False,False,False];s.close();p.close.assert_called_once()
 def test_broken_command_pipe_still_cleans_up_worker(self):
  s,p,pipe=self.session([True,True,False]);pipe.send.side_effect=BrokenPipeError
  s.close();p.kill.assert_called_once();p.close.assert_called_once();pipe.close.assert_called_once()
 def test_timeout_does_not_falsely_claim_unstoppable_worker_was_stopped(self):
  s,p,pipe=self.session([True,True,True]);pipe.poll.return_value=False
  with self.assertRaisesRegex(ValueError,'shutdown is incomplete'):s.receive()
  self.assertIs(s.process,p);p.close.assert_not_called()

if __name__=='__main__':unittest.main()

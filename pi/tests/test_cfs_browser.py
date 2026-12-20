import http.client,json,threading,unittest,uuid,tempfile
from http.server import ThreadingHTTPServer
from cfs_browser import handler
from cfs_live import LiveCfs
from test_cfs_live import FakeBridge

class CfsHttpTests(unittest.TestCase):
 def setUp(self):
  self.bridge=FakeBridge();self.controller=LiveCfs(lambda:self.bridge);self.server=ThreadingHTTPServer(('127.0.0.1',0),handler(self.controller));self.server.daemon_threads=False;self.thread=threading.Thread(target=self.server.serve_forever,daemon=True);self.thread.start()
 def tearDown(self):self.server.shutdown();self.server.server_close();self.controller.close();self.thread.join()
 def call(self,method,path,body=None,headers=None):
  conn=http.client.HTTPConnection('127.0.0.1',self.server.server_port,timeout=5)
  h={'Content-Type':'application/json'};h.update(headers or {});conn.request(method,path,json.dumps(body) if body is not None else None,h);r=conn.getresponse();data=r.read();status=r.status;heads=dict(r.getheaders());conn.close();return status,data,heads
 def request(self,name,**kw):return dict(command=name,revision=self.controller.revision,session_id=self.controller.session_id,request_id=str(uuid.uuid4()),**kw)
 def test_real_http_connect_step_and_duplicate(self):
  code,body,_=self.call('POST','/api/command',self.request('connect'));self.assertEqual(code,200)
  req=self.request('step',seconds=.04);a=self.call('POST','/api/command',req);b=self.call('POST','/api/command',req)
  self.assertEqual(a[1],b[1]);self.assertEqual(json.loads(a[1])['state']['seconds'],.04)
 def test_host_and_origin_protection(self):
  self.assertEqual(self.call('GET','/',headers={'Host':'evil.example'})[0],403)
  self.assertEqual(self.call('POST','/api/command',self.request('connect'),{'Origin':'https://evil.example'})[0],403)
  self.assertFalse(self.controller.snapshot()['connected'])
 def test_assets_and_security_headers(self):
  for path in ('/','/cfs.js','/cfs.css'):
   code,body,h=self.call('GET',path);self.assertEqual(code,200);self.assertGreater(len(body),100);self.assertIn("frame-ancestors 'none'",h['Content-Security-Policy'])
 def test_export_is_not_a_checkpoint(self):
  code,body,_=self.call('GET','/api/trace.json');self.assertEqual(code,200);self.assertFalse(json.loads(body)['restorable_checkpoint'])
 def test_invalid_json_and_stale_request_do_not_advance(self):
  req=self.request('connect');self.call('POST','/api/command',req);req.update(request_id=str(uuid.uuid4()),command='step',seconds=1)
  code,body,_=self.call('POST','/api/command',req);self.assertEqual(code,400);self.assertEqual(self.controller.sequence,0)
 def test_pause_endpoint_confirms_all_computers(self):
  self.call('POST','/api/command',self.request('connect'));code,body,_=self.call('POST','/api/command',{'command':'pause_request'})
  self.assertEqual(code,200);self.assertTrue(json.loads(body)['state']['all_computers_paused'])
 def test_recording_download_requires_closed_file(self):
  # Receiving the body does not imply the server has closed its file handle.
  # Keep the directory until tearDown has joined all request threads.
  directory=self.enterContext(tempfile.TemporaryDirectory())
  self.controller.recording_directory=directory
  self.call('POST','/api/command',self.request('connect'))
  self.call('POST','/api/command',self.request('record_start'))
  self.assertEqual(self.call('GET','/api/recording.jsonl')[0],409)
  self.call('POST','/api/command',self.request('step',seconds=.02))
  self.call('POST','/api/command',self.request('record_stop'))
  code,data,headers=self.call('GET','/api/recording.jsonl')
  self.assertEqual(code,200);self.assertEqual(headers['Content-Type'],'application/x-ndjson')
  rows=[json.loads(line) for line in data.splitlines()]
  self.assertEqual([r['kind'] for r in rows],['start','barrier','end'])

 def test_raw_wire_download_keeps_full_words_and_rejects_active_history(self):
  import test_cfs_live_capture as fixture
  from unittest.mock import patch
  from mission_wire_history import CLOCKS,verify
  from pathlib import Path
  directory=self.enterContext(tempfile.TemporaryDirectory())
  self.controller.factory=lambda:fixture.Bridge()
  self.controller.recording_directory=directory
  self.controller.runtime_identity=fixture.identity()
  with patch('cfs_live.definition_identities',return_value=dict.fromkeys(CLOCKS,'3'*64)):
   self.assertEqual(self.call('GET','/api/wire-recording.jsonl')[0],409)
   self.assertEqual(self.call('POST','/api/command',self.request('connect'))[0],200)
   self.assertEqual(self.call('POST','/api/command',self.request('wire_record_start'))[0],200)
   self.assertEqual(self.call('GET','/api/wire-recording.jsonl')[0],409)
   self.assertEqual(self.call('POST','/api/command',self.request('step',seconds=.04))[0],200)
   self.assertEqual(self.call('POST','/api/command',self.request('wire_record_stop'))[0],200)
  code,data,headers=self.call('GET','/api/wire-recording.jsonl')
  self.assertEqual(code,200);self.assertEqual(headers['Content-Type'],'application/x-ndjson')
  self.assertEqual(data,self.controller.wire_recording.history.path.read_bytes())
  download=Path(directory)/'download.jsonl';download.write_bytes(data)
  self.assertEqual(verify(download)['frames'],dict.fromkeys(CLOCKS,2))
  self.assertEqual(self.call('GET','/api/wire-recording.jsonl',headers={'Host':'evil.example'})[0],403)

 def test_acceptance_preserves_server_failure_and_uses_current_revision_for_pause(self):
  from cfs_browser_acceptance import run
  def fail(name,action):
   if name=='LM' and action=='step':raise RuntimeError('injected telemetry failure')
  self.bridge.hook=fail
  report=run('http://127.0.0.1:'+str(self.server.server_port))
  self.assertFalse(report['passed'])
  self.assertIn('injected telemetry failure',report['error'])
  self.assertEqual(report['failed_command'],'step')
  self.assertIn('state',report['failure_response'])
  self.assertNotIn('pause_error',report)
  self.assertTrue(self.controller.snapshot()['all_computers_paused'])

 def test_segmented_download_streams_valid_continuous_history_and_rejects_corruption(self):
  import test_cfs_live_capture as fixture
  from unittest.mock import patch
  from mission_wire_history import CLOCKS,verify
  from segmented_recording import manifest,iter_lines
  from pathlib import Path
  directory=self.enterContext(tempfile.TemporaryDirectory())
  self.controller.factory=lambda:fixture.Bridge();self.controller.recording_directory=directory;self.controller.runtime_identity=fixture.identity()
  with patch('cfs_live.definition_identities',return_value=dict.fromkeys(CLOCKS,'3'*64)):
   self.assertEqual(self.call('POST','/api/command',self.request('connect'))[0],200)
   self.assertEqual(self.call('POST','/api/command',self.request('wire_record_start',max_bytes=100000,segment_bytes=4096))[0],200)
   self.assertEqual(self.call('POST','/api/command',self.request('step',seconds=.2))[0],200)
   self.assertEqual(self.call('POST','/api/command',self.request('wire_record_stop'))[0],200)
  path=self.controller.wire_recording.history.path
  code,data,headers=self.call('GET','/api/wire-recording.jsonl');self.assertEqual(code,200)
  self.assertEqual(data,''.join(iter_lines(path)).encode());self.assertEqual(int(headers['Content-Length']),len(data))
  download=Path(directory)/'flattened.jsonl';download.write_bytes(data)
  self.assertEqual(verify(download)['frames'],dict.fromkeys(CLOCKS,10))
  part=path.parent/manifest(path)['parts'][1]['file'];part.write_bytes(part.read_bytes().replace(b'barrier',b'BARRIER',1))
  self.assertEqual(self.call('GET','/api/wire-recording.jsonl')[0],409)
if __name__=='__main__':unittest.main()


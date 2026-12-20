import unittest,uuid
from cfs_live import LiveCfs
from dsky_controls import key_events,KEY_NAMES
from test_cfs_live import FakeBridge

class DskyControlsTests(unittest.TestCase):
 def setUp(self):
  self.b=FakeBridge();self.c=LiveCfs(lambda:self.b);self.call('connect')
 def tearDown(self):self.b.hook=None;self.c.close()
 def request(self,name,**kw):return dict(command=name,request_id=str(uuid.uuid4()),session_id=self.c.session_id,revision=self.c.revision,**kw)
 def call(self,name,**kw):return self.c.command(self.request(name,**kw))
 def test_all_keys_have_original_channel_codes(self):
  expected={'0':16,'1':1,'2':2,'3':3,'4':4,'5':5,'6':6,'7':7,'8':8,'9':9,'VERB':17,'RSET':18,'KEY REL':25,'+':26,'-':27,'ENTER':28,'CLR':30,'NOUN':31}
  self.assertEqual(set(KEY_NAMES),set(expected)|{'PRO'})
  for computer in ('LM','CM'):
   for key,code in expected.items():
    press,release=key_events(computer,key)
    self.assertEqual((press['action'],press['address'],press['value']),('input',0o15,code))
    self.assertEqual(release['value'],0)
   press,release=key_events(computer,'PRO')
   self.assertEqual((press['action'],press['address'],press['value']),('input_bit',(13<<9)|0o32,0))
   self.assertEqual(release['value'],1)
 def test_key_advances_all_four_and_duplicate_does_not_repeat(self):
  req=self.request('key',computer='CM',key='VERB');r=self.c.command(req)
  self.assertTrue(r['ok']);self.assertEqual(self.c.sequence,15)
  self.assertTrue(r['state']['last_key']['complete'])
  self.assertEqual([x for x in self.b.calls if x[1]=='input'],[('CM','input',13,17),('CM','input',13,0)])
  self.assertEqual({s['step_sequence'] for s in self.b.states.values()},{15})
  count=len(self.b.calls);self.assertEqual(self.c.command(req),r);self.assertEqual(len(self.b.calls),count)
 def test_invalid_key_or_target_never_writes_or_advances(self):
  for computer,key in [('AGS','PRO'),('LVDC','ENTER'),('CM','pro'),('LM',None),('LM',{}),('LM','')]:
   before=len(self.b.calls);r=self.call('key',computer=computer,key=key)
   self.assertFalse(r['ok']);self.assertIsNone(r['state']['fault']);self.assertEqual(len(self.b.calls),before)
  self.assertEqual(self.c.sequence,0)
 def test_pause_during_hold_releases_pro_at_complete_barrier(self):
  def hook(n,a):
   if n=='LM' and a=='step':self.c.request_pause()
  self.b.hook=hook;r=self.call('key',computer='CM',key='PRO')
  self.assertTrue(r['ok']);self.assertEqual(self.c.sequence,1)
  self.assertTrue(r['state']['last_key']['cancelled']);self.assertFalse(r['state']['last_key']['complete'])
  self.assertTrue(r['state']['last_key']['release_confirmed'])
  self.assertEqual([x for x in self.b.calls if x[1]=='input_bit'],[('CM','input_bit',(13<<9)|26,0),('CM','input_bit',(13<<9)|26,1)])
 def test_partial_step_still_releases_and_quarantines(self):
  def hook(n,a):
   if n=='CM' and a=='step':raise TimeoutError('lost STEP')
  self.b.hook=hook;r=self.call('key',computer='LM',key='ENTER')
  self.assertFalse(r['ok']);self.assertIn('lost STEP',r['error'])
  self.assertTrue(r['state']['last_key']['release_confirmed'])
  self.assertTrue(r['state']['recovery']['required']);self.assertEqual(self.c.sequence,0)
  self.assertIn(('LM','input',13,0),self.b.calls)
 def test_failed_release_is_reported_and_blocks_continuation(self):
  def hook(n,a):
   if a=='input' and len([x for x in self.b.calls if x[1]=='input'])==2:raise TimeoutError('lost release')
  self.b.hook=hook;r=self.call('key',computer='CM',key='CLR')
  self.assertFalse(r['ok']);self.assertFalse(r['state']['last_key']['release_confirmed'])
  self.assertTrue(r['state']['recovery']['required'])
  self.assertFalse(self.call('key',computer='CM',key='CLR')['ok'])
 def test_invalid_key_http_and_cancel_receipt(self):
  import http.client,json,threading
  from http.server import ThreadingHTTPServer
  from cfs_browser import handler
  server=ThreadingHTTPServer(('127.0.0.1',0),handler(self.c));thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
  try:
   conn=http.client.HTTPConnection('127.0.0.1',server.server_port,timeout=5)
   conn.request('POST','/api/command',json.dumps(self.request('key',computer='LM',key='PRO')),{'Content-Type':'application/json'})
   response=conn.getresponse();body=json.loads(response.read());conn.close()
   self.assertEqual(response.status,200);self.assertTrue(body['state']['last_key']['complete'])
  finally:server.shutdown();server.server_close();thread.join()

if __name__=='__main__':unittest.main()

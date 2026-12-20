import unittest,uuid
from deda_controls import request,display
from original_cfs_client import encode
from cfs_live import LiveCfs
from test_cfs_live import FakeBridge

class DedaTests(unittest.TestCase):
 def setUp(self):
  self.b=FakeBridge();self.b.states['AGS']['state'].update(deda_digits=[0]*9,deda_updates=0)
  self.c=LiveCfs(lambda:self.b);self.call('connect')
 def tearDown(self):self.b.hook=None;self.c.close()
 def req(self,name,**kw):return dict(command=name,request_id=str(uuid.uuid4()),session_id=self.c.session_id,revision=self.c.revision,**kw)
 def call(self,name,**kw):return self.c.command(self.req(name,**kw))
 def test_signed_decimal_encoding_preserves_negative_zero(self):
  self.assertEqual(request('enter','410','-00000'),('deda_enter',0o410,100000))
  self.assertEqual(request('enter','777','-99999'),('deda_enter',0o777,199999))
  self.assertEqual(request('enter','000','+99999'),('deda_enter',0,99999))
  self.assertEqual(request('read','410'),('deda_read',0o410,0))
  self.assertEqual(encode('AGS',*request('read','410'))[5],16)
  self.assertEqual(encode('AGS',*request('enter','410','-00000'))[5],17)
 def test_bad_inputs_never_touch_hardware(self):
  for args in [dict(operation='read',address='888'),dict(operation='enter',address='410',value='12345'),dict(operation='enter',address='410',value='+123456'),dict(operation='read',address=410),dict(operation='hold',address='410'),dict(operation='bad')]:
   count=len(self.b.calls);r=self.call('deda',**args)
   self.assertFalse(r['ok']);self.assertIsNone(r['state']['fault']);self.assertEqual(len(self.b.calls),count)
 def test_old_runtime_is_rejected_without_a_write(self):
  del self.b.states['AGS']['state']['deda_digits'];count=len(self.b.calls)
  r=self.call('deda',operation='read',address='410')
  self.assertFalse(r['ok']);self.assertEqual(len(self.b.calls),count)
 def test_enter_and_duplicate_advance_one_sequence_only(self):
  q=self.req('deda',operation='enter',address='410',value='-00000');r=self.c.command(q)
  self.assertTrue(r['ok']);self.assertEqual(self.c.sequence,165)
  self.assertTrue(r['state']['last_deda']['complete'])
  self.assertIn(('AGS','deda_enter',0o410,100000),self.b.calls)
  count=len(self.b.calls);self.assertEqual(self.c.command(q),r);self.assertEqual(len(self.b.calls),count)
 def test_clear_and_hold_preserve_other_discretes(self):
  for op,bit in [('clear',13),('hold',12)]:
   count=len(self.b.calls);r=self.call('deda',operation=op);self.assertTrue(r['ok'])
   calls=[c for c in self.b.calls[count:] if c[1]!='step']
   self.assertEqual(calls[0],('AGS','input_bit',(bit<<9)|5,0))
   self.assertTrue(all(c[1]=='input_bit' for c in calls));self.assertEqual(len(calls),6)
  self.assertEqual(self.c.sequence,220)
 def test_pause_releases_all_deda_keys_and_does_not_submit_payload(self):
  self.b.hook=lambda n,a:self.c.request_pause() if n=='LM' and a=='step' else None
  r=self.call('deda',operation='enter',address='410',value='+10000')
  self.assertTrue(r['ok']);self.assertEqual(self.c.sequence,1)
  self.assertTrue(r['state']['last_deda']['cancelled']);self.assertFalse(r['state']['last_deda']['complete'])
  self.assertTrue(r['state']['last_deda']['release_confirmed'])
  self.assertFalse(any(c[1]=='deda_enter' for c in self.b.calls))
 def test_release_failure_quarantines(self):
  def hook(n,a):
   if a=='input_bit' and self.b.calls[-1][2]==(10<<9)|5:raise TimeoutError('lost release')
  self.b.hook=hook;r=self.call('deda',operation='hold')
  self.assertFalse(r['ok']);self.assertTrue(r['state']['recovery']['required'])
  self.assertFalse(r['state']['last_deda']['release_confirmed'])
 def test_display_uses_real_digits_and_blanks(self):
  self.assertFalse(display({'deda_digits':[0]*9,'deda_updates':0})['available'])
  self.assertEqual(display({'deda_digits':[4,1,0,1,0,0,0,0,0],'deda_updates':9})['value'],'-00000')
  self.assertEqual(display({'deda_digits':[15]*9,'deda_updates':18})['value'],'      ')

if __name__=='__main__':unittest.main()

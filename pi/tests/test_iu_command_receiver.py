import unittest
from iu_command_receiver import IuCommandReceiver

def config():return dict(powered=True,initial_enabled=False,failed_enable=False,shorted_enable=False,stuck_reset=False,transfer_s=.175,provenance='AS512 IU026; virtualWire PIO043/057/137 mapping, D.S200 reset; estimated decoded transfer boundary using 175ms source word interval, no RF decoding')
def advance(p,t,good=True):
 while p.seconds<t:p.advance(min(t,p.seconds+.02),good)
class ReceiverTests(unittest.TestCase):
 def test_enable_transfer_latch_reset_and_no_overwrite(self):
  p=IuCommandReceiver(config());self.assertFalse(p.receive(123,True,0));p.command(0o26,0);self.assertTrue(p.receive(123,True,0));advance(p,.174);self.assertEqual(p.drain_inputs(),[])
  advance(p,.175);r=p.drain_inputs();self.assertEqual([x['command'] for x in r],['input','input_bit','interrupt_source']);self.assertEqual(r[0]['value'],123);self.assertEqual(r[1]['bit'],3);self.assertEqual(r[2]['bit'],21)
  self.assertFalse(p.receive(456,False,p.seconds));p.output(0o16,1<<13,p.seconds);self.assertEqual(p.drain_inputs()[-1]['level'],0);self.assertFalse(p.receive(456,False,p.seconds))
  p.output(0o12,1<<13,p.seconds);self.assertTrue(p.receive(456,False,p.seconds));advance(p,.35);self.assertEqual(p.accepted,2)
 def test_failed_enable_short_and_stuck_reset(self):
  for n,expected in [('failed_enable',False),('shorted_enable',True),('stuck_reset',False)]:
   c=config();c[n]=True;p=IuCommandReceiver(c);p.command(0o26,0);self.assertEqual(p.receive(0,False,0),expected)
 def test_power_and_midword_link_loss_do_not_replay(self):
  p=IuCommandReceiver(config());p.config['powered']=False;p.command(0o26,0);p.config['powered']=True;self.assertFalse(p.enabled)
  p.command(0o26,0);p.receive(123,True,0);advance(p,.02,False);advance(p,.2);self.assertEqual(p.accepted,0);self.assertEqual(p.rejected,1)
  p.receive(123,True,p.seconds);p.config['powered']=False;advance(p,.22);p.config['powered']=True;advance(p,.4);self.assertEqual(p.accepted,0)
 def test_power_loss_clears_asserted_input_and_interrupt(self):
  p=IuCommandReceiver(config());p.command(0o26,0);p.receive(123,True,0);advance(p,.175);p.drain_inputs();p.config['powered']=False;advance(p,.18)
  rows=p.drain_inputs();self.assertEqual(rows[0]['value'],0);self.assertEqual(rows[-1]['level'],0)
 def test_invalid_inputs_atomic(self):
  p=IuCommandReceiver(config());before=p.snapshot()
  for word,mode in [(True,True),(-1,False),(1<<26,True),(1,1)]:
   with self.assertRaises(ValueError):p.receive(word,mode,0)
   self.assertEqual(p.snapshot(),before)
  with self.assertRaises(ValueError):p.output(0o16,-1,0)
  self.assertEqual(p.snapshot(),before)
 def test_integrated_selector_and_original_reset_output(self):
  from saturn_flight import SaturnFlight
  from saturn_flight_fixture import configuration
  c=configuration();c['command_receiver']=config();p=SaturnFlight(c)
  p.consume_selector(dict(sequence=1,cycle=0,stage_mask=0o40000000,address=0o26));p.command_receiver.receive(123,True,0)
  for i in range(9):p.advance((i+1)*.02)
  rows=p.drain_inputs();self.assertTrue(any(x.get('port')==0o43 and x.get('value')==123 for x in rows))
  cycle=2300;p.advance(cycle*168/2048000);p.consume(dict(sequence=1,cycle=cycle,address=0o16,value=1<<13))
  self.assertFalse(p.command_receiver.latched);self.assertTrue(p.command_receiver.reset)
  self.assertEqual(p.drain_inputs()[-1]['level'],0);self.assertIn('command_receiver',p.snapshot())
if __name__=='__main__':unittest.main()

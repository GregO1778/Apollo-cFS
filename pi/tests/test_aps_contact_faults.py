import copy,itertools,unittest
from ascent_engine import AscentEngine
class ContactFaultTests(unittest.TestCase):
 def config(self,**faults):return dict(thrust_n=15000,isp_s=300,control='selected',command_acquisition='maintained_on',provenance='Estimated command-contact matrix',command_faults=faults)
 def test_1152_fault_command_authority_safety_combinations(self):
  count=0
  for acquisition,onfault,offfault,on,off,ags,armed,disarmed,connected in itertools.product(('maintained_on','off_then_on'),('normal','stuck_asserted','stuck_deasserted'),('normal','stuck_asserted','stuck_deasserted'),*( [(False,True)]*6 )):
   e=AscentEngine(self.config(on=onfault,off=offfault));word=0o777777&(~0o2000 if on else 0o777777)&(~0o1000 if off else 0o777777);lm=dict(channel30=(0o1000 if ags else 0)|(4 if disarmed else 0),channel11=(0o10000 if on else 0)|(0o20000 if off else 0))
   e.config['command_acquisition']=acquisition
   if acquisition=='off_then_on':e.step(.02,0o776777,dict(channel30=0o1000 if ags else 0,channel11=0o20000),True,10,True)
   acquired=acquisition=='maintained_on' or (onfault!='stuck_asserted' and offfault!='stuck_deasserted')
   actual=e.step(.02,word,lm,armed,10,connected)[0];a=on if onfault=='normal' else onfault=='stuck_asserted';b=off if offfault=='normal' else offfault=='stuck_asserted'
   self.assertEqual(actual,15000 if connected and armed and not disarmed and acquired and a and not b else 0);count+=1
  self.assertEqual(count,1152)
 def test_off_open_retains_latch_until_disarm(self):
  e=AscentEngine(self.config(off='stuck_deasserted'));lm=dict(channel30=0o1000,channel11=0)
  self.assertEqual(e.step(.02,0o775777,lm,True,10,True)[0],15000)
  self.assertEqual(e.step(.02,0o776777,lm,True,10,True)[0],15000)
  lm['channel30']|=4;self.assertEqual(e.step(.02,0o776777,lm,True,10,True)[0],0);self.assertFalse(e.maintained_on)
 def test_positive_fault_cannot_defeat_fixed_authority(self):
  c=self.config(on='stuck_asserted');c['control']='pgns';e=AscentEngine(c)
  self.assertEqual(e.step(.02,0o777777,dict(channel30=0o1000,channel11=0),True,10,True)[0],0)
 def test_caller_cannot_mutate_contact_faults(self):
  c=self.config(on='stuck_deasserted');e=AscentEngine(c);c['command_faults']['on']='stuck_asserted';self.assertEqual(e.config['command_faults']['on'],'stuck_deasserted')
 def test_bad_faults_and_invalid_step_atomic(self):
  for c in ({'wrong':'normal'},{'on':False},{'off':'open'},[]):
   cfg=self.config();cfg['command_faults']=c
   with self.assertRaises(ValueError):AscentEngine(cfg)
  e=AscentEngine(self.config(on='stuck_asserted'));before=copy.deepcopy(e.snapshot())
  with self.assertRaises(ValueError):e.step(float('nan'),0o777777,{},True,1,True)
  self.assertEqual(before,e.snapshot())
if __name__=='__main__':unittest.main()

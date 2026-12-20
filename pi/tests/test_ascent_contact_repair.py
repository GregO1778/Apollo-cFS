import unittest
from ascent_engine import AscentEngine
class ContactRepairTests(unittest.TestCase):
 def engine(self):return AscentEngine(dict(thrust_n=15000,isp_s=300,control='selected',command_acquisition='maintained_on',provenance='Engineering test'))
 def test_repaired_on_contact_readback_tracks_actual_command(self):
  e=self.engine();lm=dict(channel30=0o1000,channel11=0);e.config['command_faults']={'on':'stuck_deasserted'}
  self.assertEqual(e.step(.02,0o775777,lm,True,10,True)[0],0)
  self.assertFalse(e.snapshot()['command_contacts']['effective_on']);e.config['command_faults']={}
  self.assertEqual(e.step(.02,0o775777,lm,True,10,True)[0],15000)
  self.assertEqual(e.snapshot()['command_contacts'],dict(raw_on=True,raw_off=False,effective_on=True,effective_off=False,faults={}))
 def test_repaired_off_contact_can_shut_down_maintained_on(self):
  e=self.engine();lm=dict(channel30=0o1000,channel11=0);e.step(.02,0o775777,lm,True,10,True);e.config['command_faults']={'off':'stuck_deasserted'}
  self.assertEqual(e.step(.02,0o776777,lm,True,10,True)[0],15000)
  e.config['command_faults']={};self.assertEqual(e.step(.02,0o776777,lm,True,10,True)[0],0)
  self.assertTrue(e.snapshot()['command_contacts']['effective_off']);self.assertEqual(e.snapshot()['command_contacts']['faults'],{})
 def test_healthy_telemetry_layout_unchanged(self):
  e=self.engine();e.step(.02,0o775777,dict(channel30=0o1000,channel11=0),True,10,True);self.assertNotIn('command_contacts',e.snapshot())

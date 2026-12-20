import copy,unittest
from cm_saturn_panel import CmSaturnPanel,estimate
from saturn_spacecraft_indications import SpacecraftIndications,estimate as indications
from saturn_eds_rates import estimate as eds
class PanelTests(unittest.TestCase):
 def test_independent_wires_power_and_detachment(self):
  p=CmSaturnPanel(estimate());o=SpacecraftIndications(indications()).outputs;o['sivb_a']=o['sivb_b']=True
  p.config['failed_open']=['sivb_a'];p.advance(.02,o,dict(A=False,B=False));self.assertTrue(p.lamps['sivb_engine'])
  p.config['failed_open'].append('sivb_b');p.advance(.04,o,dict(A=False,B=False));self.assertFalse(p.lamps['sivb_engine']);self.assertAlmostEqual(p.energy_j,.02*28**2/280)
  p.config['failed_open']=[];p.config['voltage_v']=17.;p.advance(.06,o,dict(A=True,B=True));self.assertFalse(any(p.lamps.values()))
  p.config['voltage_v']=28.;p.config['connected']=False;p.advance(.08,o,dict(A=True,B=True));self.assertFalse(any(p.lamps.values()))
  p.config['connected']=True;p.advance(.10,o,dict(A=True,B=True));self.assertTrue(p.lamps['sivb_engine']);self.assertTrue(p.lamps['lv_rate'])
 def test_commanded_ullage_does_not_imply_thrust(self):
  p=CmSaturnPanel(estimate());o=SpacecraftIndications(indications()).outputs;o['ullage_commanded']=True;p.advance(.02,o,dict(A=False,B=False));self.assertTrue(p.lamps['ullage']);self.assertFalse(o['ullage_thrust_present'])
 def test_invalid_sample_atomic(self):
  p=CmSaturnPanel(estimate());before=p.snapshot();o=SpacecraftIndications(indications()).outputs;o['sii_a']=[False]
  with self.assertRaises(ValueError):p.advance(.02,o,dict(A=False,B=False))
  self.assertEqual(before,p.snapshot())
 def test_integrated_selector_and_copy_equivalence(self):
  from saturn_flight_fixture import configuration
  from saturn_flight import SaturnFlight
  c=configuration();c.update(cm_panel=estimate(),spacecraft_indications=indications(),eds_rates=eds());p=SaturnFlight(c)
  p.advance(168/2048000);p.consume_selector(dict(sequence=1,cycle=1,stage_mask=0o40000000,address=0o163));p.advance(p.seconds+.02)
  self.assertTrue(p.cm_panel.lamps['sivb_engine']);a=p._transaction_copy();b=copy.deepcopy(p)
  a.advance(a.seconds+.02);b.advance(b.seconds+.02);self.assertEqual(a.snapshot(),b.snapshot());self.assertLess(p.cm_panel.energy_j,a.cm_panel.energy_j)
 def test_missing_source_rejected(self):
  from saturn_flight_fixture import configuration
  from saturn_flight import SaturnFlight
  c=configuration();c['cm_panel']=estimate()
  with self.assertRaises(ValueError):SaturnFlight(c)
if __name__=='__main__':unittest.main()

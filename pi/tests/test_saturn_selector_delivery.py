import unittest
from saturn_flight import SaturnFlight
from saturn_flight_fixture import configuration
from sii_control_routing import estimate as routing
from sic_engine_cant import estimate as cant
class DeliveryTests(unittest.TestCase):
 def test_available_but_unconfigured_is_missing(self):
  p=SaturnFlight(configuration());p.consume_selector(dict(sequence=1,cycle=0,stage_mask=0o40000000,address=0o26))
  r=p.snapshot()['selector_delivery']['IU/026'];self.assertEqual(r['missing_consumers'],['iu_command_receiver']);self.assertEqual(r['missed_events'],1)
 def test_multifunction_selector_requires_every_consumer(self):
  c=configuration();c['sii_control_routing']=routing();p=SaturnFlight(c);p.consume_selector(dict(sequence=1,cycle=0,stage_mask=0o40000000,address=0o34))
  r=p.selector_delivery['IU/034'];self.assertEqual(r['delivered_to'],['sii_control_routing']);self.assertEqual(r['missing_consumers'],['sic_engine_cant'])
  c['sic_cant']=cant(c['engines']['SIC'],0);p=SaturnFlight(c);p.consume_selector(dict(sequence=1,cycle=0,stage_mask=0o40000000,address=0o34));self.assertEqual(p.selector_delivery['IU/034']['missing_consumers'],[])
 def test_stage_owned_consumer_is_recorded(self):
  from test_sivb_passivation import config
  c=configuration();c['propulsion']['stages']['SIVB']['passivation']=config();p=SaturnFlight(c);p.consume_selector(dict(sequence=1,cycle=0,stage_mask=0o10000000,address=0o57))
  r=p.selector_delivery['SIVB/057'];self.assertEqual(r['delivered_to'],['sivb_passivation']);self.assertEqual(r['missing_consumers'],[])
 def test_observed_template_address_remains_unknown(self):
  p=SaturnFlight(configuration());p.consume_selector(dict(sequence=1,cycle=0,stage_mask=0o40000000,address=0));self.assertEqual(p.selector_delivery['IU/000']['missing_consumers'],['unknown_selector'])
 def test_invalid_event_preserves_ledger(self):
  p=SaturnFlight(configuration())
  with self.assertRaises(ValueError):p.consume_selector(dict(sequence=1,cycle=0,stage_mask=1,address=0))
  self.assertEqual(p.selector_delivery,{})
if __name__=='__main__':unittest.main()

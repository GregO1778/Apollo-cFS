import copy,unittest
from saturn_remaining_hardware import configuration,install
from package2_mission_configuration import configuration as base
from saturn_flight import SaturnFlight

class RemainingHardwareTests(unittest.TestCase):
    def test_overlay_preserves_source_and_propulsion_points(self):
        original=base();before=copy.deepcopy(original);c=install(original)
        self.assertEqual(original,before)
        for stage in ('SIC','SII','SIVB'):
            for field in ('dry_kg','fuel_kg','oxidizer_kg','engines','engine_thrust_n','engine_flow_kg_s'):
                self.assertEqual(c['propulsion']['stages'][stage][field],original['propulsion']['stages'][stage][field])
        self.assertEqual(SaturnFlight(c).propulsion.mass,SaturnFlight(original).propulsion.mass)
        with self.assertRaisesRegex(ValueError,'already'):install(c)
    def test_new_selector_contacts_reach_configured_consumers(self):
        # Fresh configuration per contact isolates command delivery from sequence
        # interlocks; separate transient tests qualify their resulting behavior.
        cases={'IU':(0o26,0o112,0o72,0o52,0o7,0o172,0o5,0o133,0o44,0o141,0o2),
               'SIVB':(0o35,0o77,0o103,0o34,0o125,0o65,0o177,0o137,0o146,0o166,0o126,0o132,0o56,0o122,0o73,0o33,0o114,0o165,0o62,0o123,0o101,0o1,0o76,0o175,0o173,0o133,0o44,0o107,0o47,0o4,0o24,0o154,0o27,0o147,0o127,0o17,0o5,0o142,0o141,0o6,0o57,0o116,0o3,0o52,0o25,0o64)}
        for stage,addresses in cases.items():
            for address in addresses:
                with self.subTest(stage=stage,address=oct(address)):
                    p=SaturnFlight(configuration());p.consume_selector(dict(sequence=1,cycle=0,stage_mask={'IU':0o40000000,'SIVB':0o10000000}[stage],address=address))
                    row=p.selector_delivery[f'{stage}/{address:03o}'];self.assertEqual(row['missing_consumers'],[]);self.assertEqual(row['missed_events'],0)
    def test_complete_mass_accounting_at_unpowered_boundary(self):
        p=SaturnFlight(configuration());initial=p.propulsion.mass
        p.advance(.02);s=p.propulsion
        self.assertAlmostEqual(s.mass+s.released_mass+s.external_consumed_mass+sum(x['burned'] for x in s.stages.values()),initial,places=7)
    def test_native_harness_obeys_configured_pad_ignition(self):
        from saturn_flight_acceptance import native
        c=configuration();c['pad']['ignition_seconds']=.02
        r=native(.04,c);self.assertTrue(r['passed']);self.assertTrue(r['plant']['pad']['held'])
        self.assertEqual(r['plant']['propulsion']['stages']['SIC']['starts'],1)
    def test_every_source_address_delivered_or_rejected_by_specific_interlock(self):
        from saturn_selector_coverage import inventory
        report=inventory('original/programs/AS512/GFP_DATA_PACK.lvdc')
        expected={'SIC/157':'Unarmed separation','SIC/122':'Unarmed separation','SII/034':'Upper stage start','SII/007':'Upper stage start','SII/042':'Unarmed aft-interstage','SII/002':'Unarmed separation','SIVB/023':'Upper stage start'}
        rejected={};delivered=0
        for row in report['selectors']:
            if row['source_template_only']:continue
            stage,address=row['address'].split('/');p=SaturnFlight(configuration())
            try:p.consume_selector(dict(sequence=1,cycle=0,stage_mask={'SIC':0o2000000,'SII':0o4000000,'SIVB':0o10000000,'IU':0o40000000}[stage],address=int(address,8)))
            except ValueError as e:
                self.assertIn(row['address'],expected);self.assertIn(expected[row['address']],str(e));rejected[row['address']]=str(e)
                self.assertEqual(p.selector_delivery,{})
            else:self.assertEqual(p.selector_delivery[row['address']]['missing_consumers'],[],row['address']);delivered+=1
        self.assertEqual(set(rejected),set(expected));self.assertEqual(delivered,187)
    def test_interlocked_commands_deliver_after_physical_prerequisites(self):
        from saturn_flight_acceptance import integrate
        # In-flight bench condition: no launch-pad attachment. Engine, separation,
        # start-readiness and command-order interlocks remain enabled.
        def fresh():
            c=configuration();c.pop('pad');c['position_m']=[v*1.01 for v in c['position_m']];return SaturnFlight(c)
        def command(p,stage,address,cycle):
            integrate(p,cycle*168/2048000);p.consume_selector(dict(sequence=p.propulsion.sequence+1,cycle=cycle,stage_mask={'SIC':0o2000000,'SII':0o4000000,'SIVB':0o10000000}[stage],address=address))
            self.assertEqual(p.selector_delivery[f'{stage}/{address:03o}']['missing_consumers'],[])
        for start_address in (0o34,0o7):
            p=fresh()
            for stage,address,cycle in [('SIC',0o143,1),('SIC',0o156,2),('SIC',0o157,3),('SIC',0o122,4),('SII',start_address,1000)]:command(p,stage,address,cycle)
            self.assertFalse(p.propulsion.stages['SIC']['attached']);self.assertEqual(p.propulsion.stages['SII']['starts'],1)
        p=fresh()
        for stage,address,cycle in [('SIC',0o143,1),('SIC',0o157,2),('SII',0o163,1000),('SII',0o42,1001),('SII',0o77,2000),('SII',0o2,2001),('SIVB',0o151,3000),('SIVB',0o23,3001)]:command(p,stage,address,cycle)
        self.assertFalse(p.propulsion.stages['SII']['attached']);self.assertEqual(p.propulsion.stages['SIVB']['starts'],1)

if __name__=='__main__':unittest.main()

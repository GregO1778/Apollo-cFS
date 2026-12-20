import copy
import unittest
from saturn_fcc import FlightControlComputer
from saturn_fcc_selectors import FccSelectors,IU
from saturn_stage_control import SaturnStageControl
from tests.test_saturn_stage_control import config,feedback


def configuration():
    c=config()
    for point in (1,2,3):
        bank=copy.deepcopy(c['fcc']['banks']['SIC'])
        for axis in bank.values():axis['attitude_gain']=float(point+2)
        c['fcc']['banks'][str(point)]=bank
    return c


def event(sequence,cycle,address,stage=IU):
    return dict(sequence=sequence,cycle=cycle,address=address,stage_mask=stage)


class FccSelectorTests(unittest.TestCase):
    def test_power_loss_retains_bank_and_does_not_replay_lost_coil_pulse(self):
        f=FlightControlComputer(configuration()['fcc']);h=dict(powered=True,failed_coils=[],stuck_point=None,provenance='test estimate');s=FccSelectors(f,{1:'1',2:'2',3:'3'},h)
        s.consume(event(1,0,0o175),0);self.assertEqual(f.bank,'1');s.hardware['powered']=False
        f.step(168/2048000,[0,0,0],[0,0,0]);s.consume(event(2,1,0o101),f.seconds);self.assertEqual(f.bank,'1')
        s.hardware['powered']=True;f.step(168/2048000,[0,0,0],[0,0,0]);self.assertEqual(f.bank,'1')
        s.consume(event(3,2,0o101),f.seconds);self.assertEqual(f.bank,'2');self.assertEqual(s.snapshot()['rejected'][0]['reason'],'unpowered')
    def test_failed_coil_and_mechanical_jam_preserve_actual_bank(self):
        for jam in (None,2):
            f=FlightControlComputer(configuration()['fcc']);s=FccSelectors(f,{1:'1',2:'2',3:'3'},dict(powered=True,failed_coils=[1],stuck_point=jam,provenance='test estimate'))
            original=f.bank;s.consume(event(1,0,0o175),0);self.assertEqual(f.bank,original)
            f.step(168/2048000,[0,0,0],[0,0,0]);s.consume(event(2,1,0o121),f.seconds);self.assertEqual(f.bank,'2' if jam else '3')
    def test_selector_supply_failure_reaches_coupled_bank_without_disabling_fcc(self):
        from saturn_remaining_hardware import configuration as full
        from saturn_flight import SaturnFlight
        c=full();c['selector_hardware']['powered']=False;p=SaturnFlight(c);initial=p.fcc.bank
        p.consume_selector(event(1,0,0o141));self.assertEqual(p.fcc.bank,initial)
        self.assertEqual(p.selector_delivery['IU/141']['missing_consumers'],[])
        self.assertEqual(p.selectors.snapshot()['rejected'][0]['reason'],'unpowered')
    def test_invalid_selector_hardware_rejected(self):
        for change in ({'powered':1},{'failed_coils':[1,1]},{'stuck_point':6},{'provenance':''}):
            h=dict(powered=True,failed_coils=[],stuck_point=None,provenance='test');h.update(change)
            with self.assertRaises(ValueError):FccSelectors(FlightControlComputer(configuration()['fcc']),{1:'1',2:'2',3:'3'},h)

    def test_exact_cycle_switch_changes_subsequent_actuator_drive(self):
        p=SaturnStageControl(configuration(),{1:'1',2:'2',3:'3'})
        feedback(p,0,[0,.012,0]);p.consume_selector(event(1,0,0o175))
        p.step(168/2048000,[100])
        self.assertIs(p.selectors.fcc,p.fcc) # transactional deep copies must retain ownership
        self.assertEqual(p.fcc.bank,'1')
        self.assertAlmostEqual(p.fcc.output[1],3*p.ladder.channels['pitch']['radians'])
        p.consume_selector(event(2,1,0o101));p.step(168/2048000,[100])
        self.assertEqual(p.fcc.bank,'2');self.assertEqual(len(p.selectors.events),2)

    def test_optional_source_switch_points_four_and_six_require_banks(self):
        c=configuration()['fcc']
        c['banks']['4']=copy.deepcopy(c['banks']['2']);c['banks']['6']=copy.deepcopy(c['banks']['3'])
        f=FlightControlComputer(c);s=FccSelectors(f,{1:'1',2:'2',3:'3',4:'4',6:'6'})
        self.assertEqual(s.consume(event(1,0,0o141),0),4);self.assertEqual(f.bank,'4')
        f.step(168/2048000,[0,0,0],[0,0,0]);self.assertEqual(s.consume(event(2,1,0o2),f.seconds),6)
        self.assertEqual(f.bank,'6')
        f=FlightControlComputer(c);s=FccSelectors(f,{1:'1',2:'2',3:'3'})
        self.assertIsNone(s.consume(event(1,0,0o141),0));self.assertEqual(sum(s.unmodeled.values()),1)

    def test_stage_address_collision_does_not_switch(self):
        f=FlightControlComputer(configuration()['fcc']);s=FccSelectors(f,{1:'1',2:'2',3:'3'})
        self.assertIsNone(s.consume(event(1,0,0o175,0o2000000),0))
        self.assertEqual(f.bank,'SIC');self.assertEqual(sum(s.unmodeled.values()),1)

    def test_missing_reversed_duplicate_invalid_time_latch_without_switch(self):
        for e,t in ((event(2,0,0o175),0),(event(1,-1,0o175),0),(event(1,1,0o175),0),
                    (event(1,0,128),0),(event(1,0,0o175,1),0)):
            p=SaturnStageControl(configuration(),{1:'1',2:'2',3:'3'})
            before=p.fcc.snapshot()
            with self.assertRaises(ValueError):p.consume_selector(e)
            self.assertEqual(p.fcc.snapshot(),before);self.assertTrue(p.fault)
            with self.assertRaises(ValueError):p.step(.01,[0])

    def test_selector_configuration_is_required_and_complete(self):
        c=configuration();f=FlightControlComputer(c['fcc'])
        for banks in ({1:'1'}, {1:'1',2:'2',3:'missing'}, {True:'1',2:'2',3:'3'}):
            with self.assertRaises(ValueError):FccSelectors(f,banks)
        p=SaturnStageControl(c)
        with self.assertRaises(ValueError):p.consume_selector(event(1,0,0o175))
        self.assertIsNone(p.fault)

    def test_switch_point_repetition_and_all_three_mappings(self):
        f=FlightControlComputer(configuration()['fcc']);s=FccSelectors(f,{1:'1',2:'2',3:'3'})
        for i,address in enumerate((0o175,0o175,0o101,0o121)):
            if i:f.step(168/2048000,[0,0,0],[0,0,0])
            s.consume(event(i+1,i,address),f.seconds)
        self.assertEqual([e['switch_point'] for e in s.events],[1,1,2,3])
        self.assertEqual(len(f.switches),3);self.assertEqual(f.bank,'3')


if __name__=='__main__':unittest.main()

import copy,unittest
from unittest.mock import patch
from test_cm_lm_flight_link import Native,Bridge,plant
from lunar_environment import LunarEnvironment
from cm_lm_flight_link import CmLmFlightLink
from c1_cfs_powered import CfsLmComputer

ON=0o777777&~0o2000
OFF=0o777777&~0o1000

def powered():
    p=plant();p.cm.position[0]=-100
    c=copy.deepcopy(p.lm.config);c.update(armed=True,fuel_kg=2,main_engine_control='ags')
    p.lm=LunarEnvironment(c);return p

class PairedAgsTests(unittest.TestCase):
    def test_native_live_on_off_changes_force_and_inventory(self):
        p=powered();cm=Native('Artemis072');lm=Native('Luminary210');times=[]
        def source(t):times.append(t);return dict(seconds=t,discretes=ON if t==0 else OFF)
        link=CmLmFlightLink(cm,lm,p,ags_controls=source)
        link.step();fuel=p.lm.fuel;self.assertLess(fuel,2);self.assertTrue(p.lm.engine)
        link.step();self.assertEqual(p.lm.fuel,fuel);self.assertFalse(p.lm.engine)
        self.assertEqual(times,[0,.02]);self.assertEqual(link.last_ags_controls['discretes'],OFF)

    def test_required_native_source_and_stale_samples_fail_before_execution(self):
        for source in (None,lambda t:dict(seconds=t-.02,discretes=ON),lambda t:dict(seconds=t,discretes=True)):
            p=powered();cm=Native('Artemis072');lm=Native('Luminary210')
            link=CmLmFlightLink(cm,lm,p,ags_controls=source)
            with self.assertRaises(ValueError):link.step()
            with self.assertRaises(ValueError):link.step()
            self.assertEqual(cm.advances+lm.advances,0);self.assertEqual(p.lm.fuel,2)

    def test_cfs_port16_drives_vehicle_and_freshness_is_enforced(self):
        b=Bridge();p=powered()
        with patch('c1_cfs_powered.check_barrier'):
            cm=CfsLmComputer(b,'CM');lm=CfsLmComputer(b,'LM')
            for c in (cm,lm):c.command(dict(command='wire_enable'))
            b.states['AGS']['state']['ports'][16]=ON
            link=CmLmFlightLink(cm,lm,p);link.step();fuel=p.lm.fuel
            self.assertLess(fuel,2)
            b.states['AGS']['state']['ports'][16]=OFF
            link.step();self.assertEqual(p.lm.fuel,fuel)
            b.states['AGS']['step_sequence']=0
            with self.assertRaisesRegex(ValueError,'Fresh'):link.step()
            self.assertEqual(link.boundaries,2)

    def test_cfs_refuses_second_control_owner_and_faulted_ags(self):
        b=Bridge()
        with patch('c1_cfs_powered.check_barrier'):
            cm=CfsLmComputer(b,'CM');lm=CfsLmComputer(b,'LM')
            for c in (cm,lm):c.command(dict(command='wire_enable'))
            with self.assertRaises(ValueError):CmLmFlightLink(cm,lm,plant(),ags_controls=lambda t:None)
            link=CmLmFlightLink(cm,lm,plant());b.states['AGS']['fault']=1
            with self.assertRaisesRegex(ValueError,'Healthy'):link.step()
            self.assertFalse(any(x[1]=='step' for x in b.calls))

class Ags:
    program='FP8';hz=1024000
    def __init__(self):self.lib=self;self.cycles=0;self.packets=[];self.inputs=[0]*17;self.word=ON;self.fail=False
    def cpu_cycles(self):return self.cycles
    def advance(self,*a,**kw):
        if self.fail:raise ValueError('AGS execution failed')
        self.cycles+=20480
    def status(self):return dict(ports=[0]*16+[self.word],input_ports=self.inputs[:])
    def cpu_port_packet(self,*args):self.packets.append(args);return 0
    def cpu_input(self,port,value):self.inputs[port]=value;return 0

class NativeAgsTests(unittest.TestCase):
    def test_three_computers_advance_and_feedback_is_delivered(self):
        ags=Ags();p=powered();link=CmLmFlightLink(Native('Artemis072'),Native('Luminary210'),p,ags=ags)
        link.step();self.assertEqual(ags.cycles,20480);self.assertTrue(p.lm.engine)
        self.assertEqual([x[0] for x in ags.packets],[0o14,0o15,0o16])
        ags.word=OFF;link.step();self.assertFalse(p.lm.engine)
        self.assertTrue(ags.inputs[4]&0o4000)
        self.assertEqual(link.snapshot()['ags_control_sample']['source'],'native FP8')
        self.assertTrue(link.snapshot()['ags_feedback_connected'])

    def test_exclusive_owner_epoch_and_stale_engine(self):
        ags=Ags();cm=Native('Artemis072');lm=Native('Luminary210')
        with self.assertRaisesRegex(ValueError,'ownership'):CmLmFlightLink(cm,lm,plant(),ags=ags,ags_feedback=lambda x:None)
        ags.cycles=20480
        with self.assertRaisesRegex(ValueError,'epoch'):CmLmFlightLink(cm,lm,plant(),ags=ags)
        ags.cycles=0;link=CmLmFlightLink(cm,lm,plant(),ags=ags);ags.cycles=20480
        with self.assertRaisesRegex(ValueError,'Fresh'):link.step()
        self.assertEqual(cm.advances,0)

    def test_ags_execution_failure_latches_before_vehicle_propagation(self):
        ags=Ags();p=powered();link=CmLmFlightLink(Native('Artemis072'),Native('Luminary210'),p,ags=ags)
        ags.fail=True
        with self.assertRaisesRegex(ValueError,'execution failed'):link.step()
        self.assertEqual(p.cm.seconds,0);self.assertEqual(p.lm.fuel,2)
        with self.assertRaises(ValueError):link.step()
        self.assertEqual(link.cm.advances,1)

if __name__=='__main__':unittest.main()

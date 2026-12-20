import copy,unittest
from unittest.mock import patch
from cm_lm_flight_link import CmLmFlightLink
from test_cm_lm_docking import coupled
from csm_navigation import CsmNavigation
from csm_control_acceptance import configuration
from c1_cfs_powered import CfsLmComputer

def plant():
    p=coupled();p.cm.navigation=CsmNavigation(configuration()['navigation']);return p

class Native:
    def __init__(self,program):
        self.program=program;self.hz=1000.;self.wire_capture_enabled=True;self.lib=self
        self.cycles=0;self.advances=0;self.pulses=[];self.fail=False
    def cpu_cycles(self):return self.cycles
    def status(self):return dict(channel12=0,channel30=0,channel11=0,channel5=0,channel6=0,sensors=dict(cdu=[0,0,0]))
    def advance(self,*args,**kwargs):
        self.advances+=1
        if self.fail:raise ValueError('CPU failed')
        self.cycles+=20
    def command(self,c):return dict(frames=[])
    def cpu_radar(self,*args):return 0
    def cpu_pulse(self,*args):self.pulses.append(args);return 0

class Bridge:
    def __init__(self):
        state=dict(channel12=0,channel30=0,channel11=0,channel5=0,channel6=0,
                   cdu=[0,0,0],relays=[0]*16,ports=[0o777777]*17,discrete_inputs=0o777777)
        self.states={n:dict(state=copy.deepcopy(state),cycles=0,step_sequence=0,paused=1,fault=0) for n in ('CM','LM','AGS','LVDC')}
        self.calls=[]
    def command(self,name,action,address=0,value=0):
        self.calls.append((name,action,address,value))
        if action=='step':
            self.states[name]['cycles']=address*20480 if name=='AGS' else (address*5120+2)//3
            self.states[name]['step_sequence']=address
        return dict(wire_available=False)

class FlightLinkTests(unittest.TestCase):
    def test_native_both_step_once_and_feedback_is_published(self):
        cm=Native('Artemis072');lm=Native('Luminary210');seen=[];p=plant()
        link=CmLmFlightLink(cm,lm,p,seen.append);signals=link.step()
        self.assertEqual((cm.advances,lm.advances),(1,1));self.assertEqual(cm.cycles,lm.cycles)
        self.assertEqual(seen,[signals]);self.assertEqual(link.boundaries,1)
        self.assertAlmostEqual(p.cm.seconds,.02);self.assertAlmostEqual(p.lm.seconds,.02)

    def test_cfs_steps_four_computers_once_not_twice(self):
        b=Bridge()
        with patch('c1_cfs_powered.check_barrier'):
            cm=CfsLmComputer(b,'CM');lm=CfsLmComputer(b,'LM')
            cm.command(dict(command='wire_enable'));lm.command(dict(command='wire_enable'))
            link=CmLmFlightLink(cm,lm,plant());link.step();link.step()
        steps=[x for x in b.calls if x[1]=='step']
        self.assertEqual(len(steps),8)
        self.assertEqual([x[2] for x in steps],[1]*4+[2]*4)
        self.assertEqual(cm.sequence,lm.sequence)
        self.assertEqual(link.boundaries,2)
        self.assertEqual(len([x for x in b.calls if x[:2]==('AGS','ags_packet')]),6)

    def test_second_cpu_failure_stops_without_retry(self):
        cm=Native('Artemis072');lm=Native('Luminary210');p=plant();link=CmLmFlightLink(cm,lm,p)
        lm.fail=True
        with self.assertRaisesRegex(ValueError,'CPU failed'):link.step()
        self.assertEqual((cm.cycles,lm.cycles),(20,0));self.assertEqual(p.cm.seconds,0)
        with self.assertRaises(ValueError):link.step()
        self.assertEqual((cm.advances,lm.advances),(1,1));self.assertEqual(link.boundaries,0)

    def test_initialization_checks(self):
        cm=Native('Artemis072');lm=Native('Luminary210');cm.cycles=20
        with self.assertRaisesRegex(ValueError,'epoch'):CmLmFlightLink(cm,lm,plant())
        cm.cycles=0;lm.wire_capture_enabled=False
        with self.assertRaisesRegex(ValueError,'capture'):CmLmFlightLink(cm,lm,plant())
        lm.wire_capture_enabled=True;cm.bridge=object()
        with self.assertRaisesRegex(ValueError,'bridge'):CmLmFlightLink(cm,lm,plant())

    def test_shared_native_engine_and_stale_geometry_rejected(self):
        cm=Native('Artemis072');lm=Native('Luminary210');cm._handle=lm._handle=1
        with self.assertRaisesRegex(ValueError,'isolated'):CmLmFlightLink(cm,lm,plant())
        del cm._handle;del lm._handle;p=plant();p.cm.navigation.cdu[0]=1
        with self.assertRaisesRegex(ValueError,'geometry'):CmLmFlightLink(cm,lm,p)

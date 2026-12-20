import copy,unittest
from unittest.mock import patch
from c1_cfs_powered import CfsLmComputer

class BridgeStub:
    def __init__(self):
        initialization=dict(clock_words=[1,2],tephem_words=[3,4,5],reference_matrix=list(range(18)),
                            landing_site_words=list(range(6)),lm_state_vector=list(range(100,114)),csm_state_vector=list(range(200,214)))
        state=dict(cdu=[12,13,14],pgns_initialization=initialization,relays=[0]*16)
        self.states={name:dict(state=copy.deepcopy(state),cycles=0,paused=1,fault=0) for name in ('LM','CM','AGS','LVDC')}
        self.commands=[]
    def command(self,name,action,address=0,value=0):
        self.commands.append((name,action,address,value));return dict(input_read=123)

class CfsFlightAdapterTests(unittest.TestCase):
    def setUp(self):
        self.bridge=BridgeStub()
        with patch('c1_cfs_powered.check_barrier'):self.computer=CfsLmComputer(self.bridge)
    def test_cached_physical_banks_match_state_vector_addresses(self):
        self.assertEqual(self.computer.cpu_memory(3,0o226),100)
        self.assertEqual(self.computer.cpu_memory(3,0o154+13),213)
        self.assertEqual(self.computer.cpu_memory(0,0o32),12)
        self.assertEqual(self.bridge.commands,[])
        self.assertEqual(self.computer.cpu_memory(2,0o226),123)
        self.assertEqual(self.bridge.commands[-1],('LM','memory_read',0o1226,0))
    def test_invalid_reads_and_intervals_do_not_send_commands(self):
        for bank,address in ((-1,0),(8,0),(0,256),(True,0)):
            with self.assertRaises(ValueError):self.computer.cpu_memory(bank,address)
        for interval in (0,.005,.03,float('nan')):
            with self.assertRaises(ValueError):self.computer.advance(interval)
        self.assertEqual(self.bridge.commands,[])
    def test_proceed_toggles_only_its_contact(self):
        times=[]
        with patch.object(self.computer,'advance',side_effect=times.append):self.computer.command(dict(command='key',key='PRO'))
        self.assertEqual(self.bridge.commands,[('LM','input_bit',0o32|(13<<9),0),('LM','input_bit',0o32|(13<<9),1)])
        self.assertEqual(times,[.2,.1])
    def test_each_barrier_advances_all_four_before_next(self):
        with patch('c1_cfs_powered.check_barrier') as verify:self.computer.advance(.04)
        self.assertEqual(self.bridge.commands,[(n,'step',s,2) for s in (1,2) for n in ('LM','CM','AGS','LVDC')])
        self.assertEqual(verify.call_count,2)
    def test_fault_and_unpause_stop_status(self):
        self.bridge.states['LM']['fault']=1
        with self.assertRaises(ValueError):self.computer.status()
        self.bridge.states['LM']['fault']=0;self.bridge.states['LM']['paused']=0
        with self.assertRaises(ValueError):self.computer.status()

    def test_cm_routes_io_and_does_not_apply_lm_erasable_layout(self):
        with patch('c1_cfs_powered.check_barrier'):cm=CfsLmComputer(self.bridge,target='CM')
        cm.cpu_input(0o31,0o37777);cm.cpu_pulse(0o32,0o21)
        self.assertEqual(cm.cpu_memory(3,0o226),123)
        self.assertEqual(self.bridge.commands,[('CM','input',0o31,0o37777),('CM','pulse',0o32,0o21),('CM','memory_read',0o1626,0)])
        self.assertEqual(cm.status()['program_name'],'Artemis072')
        self.bridge.states['CM']['fault']=1
        with self.assertRaises(ValueError):cm.status()

    def test_navigation_capture_is_lm_only_and_bounded(self):
        with patch('c1_cfs_powered.check_barrier'):cm=CfsLmComputer(self.bridge,target='CM')
        with self.assertRaises(ValueError):cm.command(dict(command='navigation_enable'))
        with patch.object(self.bridge,'command',side_effect=[dict(navigation_available=1,navigation_word=7,navigation_cycle=12),dict(navigation_available=0)]):
            self.assertEqual(self.computer.command(dict(command='navigation_drain')),dict(frames=[dict(word=7,cycle=12)]))
        with patch.object(self.bridge,'command',return_value=dict(navigation_available=1,navigation_word=7,navigation_cycle=12)):
            with self.assertRaisesRegex(ValueError,'bounded'):self.computer.command(dict(command='navigation_drain'))

if __name__=='__main__':unittest.main()

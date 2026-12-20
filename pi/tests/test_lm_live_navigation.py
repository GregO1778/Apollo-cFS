import unittest
from unittest.mock import Mock,patch
from lm_flight_coupling import PhysicalLmCoupling


class ZeroRecovery(unittest.TestCase):
    def setUp(self):
        self.state=dict(channel12=0,sensors=dict(cdu=[0]*3))
        self.cpu=Mock(program='Luminary210',wire_capture_enabled=True,hz=100000)
        self.cpu.status.return_value=self.state
        self.cpu.command.return_value=dict(frames=[])
        self.cpu.lib.cpu_cycles.side_effect=range(0,100000,1000)
        self.model=Mock(agc=True,attitude=[1,0,0,0],stable=[1,0,0,0],engine_control='selected')
        self.model.radar_samples.return_value=[]
        self.backup=Mock()
        self.backup.status.return_value={'ports':[0]*17}
        self.backup.lib.cpu_port_packet.return_value=0
        self.link=PhysicalLmCoupling(self.cpu,self.model,step_seconds=.01,backup=self.backup)
        self.state['channel12']=0o20

    def test_no_implicit_recovery(self):
        with self.assertRaisesRegex(ValueError,'CDU zero'):
            self.link.advance(.01)

    @patch('lm_flight_coupling.deliver_backup')
    @patch('lm_flight_coupling.propagate_outputs',return_value=dict(pipa=[0]*3))
    def test_recovery(self,propagate,deliver):
        self.link.zero_recovery=True
        self.link.advance(.01)
        self.assertIsNotNone(self.link.recovery_start)
        self.state['channel12']=0
        self.cpu.lib.cpu_pulse.return_value=0
        with patch('lm_flight_coupling.gimbal_angles',return_value=[.02,0,0]):
            self.link.advance(.01)
            self.assertEqual(self.link.counts,[64,0,0])
            self.assertIsNotNone(self.link.recovery_start)
            self.state['sensors']['cdu']=[64,0,0]
            self.link.advance(.01)
            self.assertIsNotNone(self.link.recovery_start)
            self.state['sensors']['cdu']=[104,0,0]
            self.link.advance(.01)
        self.assertIsNone(self.link.recovery_start)
        self.assertEqual(self.link.counts,[104,0,0])
        self.assertEqual(self.backup.lib.cpu_port_packet.call_count,2)

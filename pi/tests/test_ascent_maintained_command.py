import unittest
from ascent_engine import AscentEngine


class MaintainedAscentTests(unittest.TestCase):
    def engine(self):
        return AscentEngine(dict(thrust_n=15000,isp_s=300,control='selected',
            command_acquisition='maintained_on',provenance='LM handbook figure 2.1-19; authority-reset engineering policy'))

    def step(self,e,on=0,selection=0,ags=0o777777,connected=True,armed=True):
        return e.step(.02,ags,dict(channel11=on,channel30=selection),armed,10,connected)[0]

    def test_pgns_positive_command_maintained_and_cutoff_dominates(self):
        e=self.engine()
        self.assertEqual(self.step(e,0o10000),15000)
        self.assertEqual(self.step(e),15000)
        self.assertEqual(self.step(e,0o30000),0)
        self.assertEqual(self.step(e),0)

    def test_ags_positive_command_and_transfer_reset(self):
        e=self.engine()
        self.assertEqual(self.step(e,0o10000),15000)
        self.assertEqual(self.step(e,selection=0o1000),0)
        self.assertEqual(self.step(e,selection=0o1000,ags=0o775777),15000)
        self.assertEqual(self.step(e,selection=0o1000),15000)
        self.assertEqual(self.step(e,selection=0o1000,ags=0o776777),0)

    def test_disconnect_and_disarm_clear_latch(self):
        for gate in ('connected','armed'):
            e=self.engine();self.step(e,0o10000)
            self.assertEqual(self.step(e,**{gate:False}),0)
            self.assertEqual(self.step(e),0)

    def test_config_rejects_unknown_mode(self):
        c=self.engine().config;c['command_acquisition']='unknown'
        with self.assertRaises(ValueError):AscentEngine(c)

if __name__=='__main__':unittest.main()

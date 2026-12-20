import copy
import unittest
from v47_navigation import procedure, run_native, assess_transfer
from cfs_procedure import run

class V47Tests(unittest.TestCase):
    def test_original_generation_transport_and_consumption(self):
        r=run_native(procedure())
        self.assertTrue(r['passed'],r.get('error'))
        self.assertTrue(r['transfer_assessment']['passed'])
        self.assertTrue(r['transfer_assessment']['data_consumed'])
        self.assertGreater(r['ags_format_visits'],0)
        bad=list(r['transfer_assessment']['expected']);bad[0]^=8
        self.assertFalse(assess_transfer(r,bad)['passed'])
        missing=copy.deepcopy(r);missing['receiver_history']=[]
        self.assertFalse(assess_transfer(missing)['passed'])
        self.assertFalse(r['full_navigation_initialization_validated'])

    def test_conflicting_wire_owner_rejected_before_connection(self):
        for action,address in [('ags_packet',0o17),('input',15),('input',4),('ags_packet',1)]:
            p={'name':'conflict','duration':.04,'events':[dict(at=0,computer='AGS',action=action,address=address,value=0)],
               'checks':[dict(at=.04,computer='AGS',path=['state','cycles'],equals=0)]}
            with self.assertRaisesRegex(ValueError,'conflicts'):
                run(p,lambda:self.fail('Bridge must not open'),navigation=True)

if __name__=='__main__':unittest.main()

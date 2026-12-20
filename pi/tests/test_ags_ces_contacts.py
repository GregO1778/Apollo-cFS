import unittest
from ags_ces_contacts import feedback
from ags_atca import AgsAtca,estimate
from test_ags_atca import AtcaTests

class CesContactsTests(unittest.TestCase):
    def state(self,**kw):return dict(channel30=0o77777,input31=0o77777,**kw) if not kw else {**self.state(),**kw}
    def test_source_bits_and_unowned_contacts(self):
        prior=0o777777;lm=self.state(channel30=0o76766)
        word=feedback(prior,lm,True,False)
        for mask in (0o40000,0o10000,0o2000,0o1000):self.assertFalse(word&mask)
        for mask in (0o20000,0o4000):self.assertTrue(word&mask)
        self.assertEqual(word&~0o77000,prior&~0o77000)
        word=feedback(word,self.state(),True,True,'auto')
        self.assertFalse(word&0o20000);self.assertFalse(word&0o4000);self.assertTrue(word&0o10000)
        self.assertTrue(word&0o40000)
    def test_mode_switch_is_independent_of_pgns_mode(self):
        lm=self.state(input31=0o57777)
        self.assertTrue(feedback(0o777777,lm,False,False,'attitude_hold')&0o20000)
        lm['input31'] &= ~0o40000
        self.assertFalse(feedback(0o777777,lm,False,False,'attitude_hold')&0o40000)
    def test_manual_direction_drives_rate_without_error_word(self):
        a=AgsAtca(estimate());m=AtcaTests().setup_vehicle();ports=[0]*17
        # Yaw+ and out of detent are active-low shared controller contacts.
        word=0o77777&~0o40000&~0o4
        self.assertEqual(a.commands(0,ports,[0,0,0],m.rcs.jets,True,0o77777,word),[3,0])
        self.assertEqual(a.commands(.04,ports,[0,0,.2],m.rcs.jets,True,0o77777,word),[0,0])
    def test_missing_shared_state_rejected(self):
        with self.assertRaises(ValueError):feedback(0o777777,dict(channel30=0),False,False)

if __name__=='__main__':unittest.main()

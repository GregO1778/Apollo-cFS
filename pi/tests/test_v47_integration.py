import copy,unittest
from v47_cfs_acceptance import execute,compare,assess_format,format_expected,signed18
from navigation_receiver_cases import execute as receiver_cases
from navigation_link import NavigationLink

class V47IntegrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.report=execute(native=True)

    def test_original_transfer_and_format(self):
        self.assertTrue(self.report['passed'],self.report.get('error'))
        self.assertTrue(self.report['format_assessment']['passed'])
        self.assertTrue(self.report['orbit_assessment']['passed'])
        self.assertFalse(self.report['full_navigation_initialization_validated'])
        self.assertGreater(compare(self.report,copy.deepcopy(self.report))['receiver_checkpoints'],16)

    def test_epoch_corruption_is_not_accepted(self):
        r=copy.deepcopy(self.report)
        r['final_computers']['AGS']['state']['navigation_initialization']['epoch_words'][12]^=1
        self.assertFalse(assess_format(r)['passed'])
        with self.assertRaises(ValueError):compare(self.report,r)

    def test_source_order_and_missing_history_are_not_accepted(self):
        for mode in ('source','history','procedure'):
            r=copy.deepcopy(self.report)
            if mode=='source':
                row=next(x for x in r['receiver_history'] if x['receiver']['word_count']==16 and x['receiver']['data_received_flag']&0o400000)
                row['source'][0]^=1
            elif mode=='history':r['receiver_history'].pop()
            else:r['procedure_sha256']='wrong'
            with self.assertRaises(ValueError):compare(self.report,r)

    def test_signed_scaling_and_epoch_carry(self):
        words=[0]*16;words[3]=8;words[7]=32768
        words[8]=0o777770;words[12]=0o400000
        expected=format_expected(words)
        self.assertEqual(expected['epoch_high'],10)
        self.assertEqual(expected['epoch_low'],0)
        self.assertEqual(expected['position_ft'][0],-512)
        self.assertEqual(expected['velocity_ft_s'][0],-8192)
        words[7]=16384
        self.assertEqual(format_expected(words)['epoch_low'],0)
        self.assertEqual(format_expected(words)['epoch_high'],9)
        words[7]=0o777770
        self.assertEqual(format_expected(words)['epoch_seconds'],16-8/8192)
        self.assertEqual(format_expected(words)['epoch_low'],0o777700)
        self.assertEqual(signed18(0o777777),-1)
        for bad in (-1,2**18,True,1.5):
            with self.assertRaises(ValueError):signed18(bad)

    def test_original_receiver_edge_cases(self):
        r=receiver_cases()
        self.assertTrue(r['passed'],{n:x.get('error') for n,x in r['cases'].items()})
        self.assertEqual(len(r['cases']),5)

    def test_unread_words_are_dropped_not_retried(self):
        link=NavigationLink();link.transmit(123,0);calls=[]
        link.deliver(1,lambda w:calls.append(w) or -2)
        link.deliver(2,lambda w:calls.append(w) or 0)
        self.assertEqual(calls,[123])
        self.assertEqual(link.snapshot(),dict(transmitted=1,accepted=0,blocked_while_unread=1,pending=0))

class IndependentOrbitTests(unittest.TestCase):
    def test_circular_orbit_against_analytic_solution(self):
        import math
        from v47_orbit_reference import propagate,MU
        radius=1800000;speed=math.sqrt(MU/radius);t=300
        state=propagate([radius,0,0,0,speed,0],t)
        angle=speed/radius*t
        exact=[radius*math.cos(angle),radius*math.sin(angle),0,-speed*math.sin(angle),speed*math.cos(angle),0]
        self.assertLess(max(abs(a-b) for a,b in zip(state,exact)),1e-4)

    def test_rotation_and_vector_corruption_fail(self):
        from v47_orbit_reference import assess
        r=copy.deepcopy(execute(native=True))
        matrix=r['final_computers']['LM']['state']['pgns_initialization']['reference_matrix']
        matrix[:6],matrix[6:12]=matrix[6:12],matrix[:6]
        self.assertFalse(assess(r)['passed'])
        r=copy.deepcopy(execute(native=True))
        r['transfer_assessment']['received'][0]+=24
        self.assertFalse(assess(r)['passed'])

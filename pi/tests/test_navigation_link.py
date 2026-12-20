from fractions import Fraction
import unittest
from navigation_link import NavigationLink

class NavigationLinkTests(unittest.TestCase):
    def test_serial_delay_and_busy_word_loss(self):
        link=NavigationLink();received=[]
        link.transmit(0o777776,0)
        self.assertEqual(link.deliver(Fraction(19,1000),lambda w:received.append(w) or 0),[])
        link.deliver(Fraction(1,50),lambda w:received.append(w) or 0)
        self.assertEqual(received,[0o777776])
        link.transmit(123,2000)
        link.deliver(Fraction(1),lambda w:-2)
        self.assertEqual(link.snapshot(),dict(transmitted=2,accepted=1,blocked_while_unread=1,pending=0))
        self.assertEqual(link.deliver(Fraction(2),lambda w:received.append(w) or 0),[])

    def test_delivery_quantization_bound_at_all_supported_intervals(self):
        for quantum in (Fraction(1,1000),Fraction(1,200),Fraction(1,100),Fraction(1,50)):
            # AGC instruction cycles are asynchronous with host delivery boundaries.
            for cycle in (0,1,85,853,1706,1707,123456):
                link=NavigationLink();link.transmit(123,cycle)
                due=Fraction(cycle*12,1024000)+Fraction(1,50)
                count=-(-due//quantum)
                before=(count-1)*quantum
                self.assertEqual(link.deliver(before,lambda word:0),[])
                boundary=count*quantum
                received=[]
                events=link.deliver(boundary,lambda word:received.append(word) or 0)
                self.assertEqual(received,[123])
                self.assertEqual(len(events),1)
                self.assertGreaterEqual(boundary-due,0)
                self.assertLess(boundary-due,quantum)

    def test_receiver_failure_preserves_uncommitted_word(self):
        link=NavigationLink();link.transmit(12,0)
        with self.assertRaises(ValueError):link.deliver(Fraction(1),lambda word:-1)
        self.assertEqual(link.snapshot()['pending'],1)
        self.assertEqual(link.snapshot()['accepted'],0)

    def test_invalid_capture_and_overflow_fail(self):
        link=NavigationLink()
        for word,cycle in ((-1,0),(0o1000000,0),(0,-1),(True,0)):
            with self.assertRaises(ValueError):link.transmit(word,cycle)
        for i in range(64):link.transmit(i,i)
        with self.assertRaises(ValueError):link.transmit(0,65)

    def test_invalid_or_backward_clock_cannot_consume_a_word(self):
        link=NavigationLink();link.transmit(12,0);received=[]
        for now in (True,None,float('nan'),float('inf'),-1,'0.02'):
            with self.subTest(now=now):
                with self.assertRaises(ValueError):link.deliver(now,lambda w:received.append(w) or 0)
                self.assertEqual(len(link.pending),1)
                self.assertIsNone(link.last_delivery)
        link.deliver(Fraction(1,100),lambda w:0)
        with self.assertRaises(ValueError):link.deliver(Fraction(1,200),lambda w:0)
        self.assertEqual(len(link.pending),1)
        link.deliver(.02,lambda w:received.append(w) or 0)
        self.assertEqual(received,[12])

    def test_ambiguous_receiver_failure_never_retries(self):
        link=NavigationLink();link.transmit(12,0);received=[]
        def uncertain(word):
            received.append(word)
            raise TimeoutError('acknowledgement lost')
        with self.assertRaisesRegex(ValueError,'uncertain'):link.deliver(.02,uncertain)
        self.assertEqual(link.snapshot()['pending'],1)
        self.assertIn('fault',link.snapshot())
        for now in (.02,.04):
            with self.assertRaisesRegex(ValueError,'restart'):link.deliver(now,lambda w:received.append(w) or 0)
        with self.assertRaisesRegex(ValueError,'restart'):link.transmit(13,100)
        self.assertEqual(received,[12])

    def test_boolean_acknowledgement_is_not_success(self):
        for acknowledgement in (False,True,0.0,None):
            link=NavigationLink();link.transmit(12,0)
            with self.assertRaisesRegex(ValueError,'invalid acknowledgement'):
                link.deliver(.02,lambda w:acknowledgement)
            self.assertEqual(link.accepted,0)
            self.assertEqual(len(link.pending),1)

if __name__=='__main__':unittest.main()

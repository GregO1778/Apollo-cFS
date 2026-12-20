import copy
import unittest
from procedure_schedule import apply_event, validate


class Bridge:
    def __init__(self, zero=0, fail=None):
        self.states={'LM':{'state':{'channel12':zero}}}
        self.calls=[];self.fail=fail
    def command(self,*args):
        self.calls.append(args)
        if args[0]==self.fail:raise ValueError('delivery failed')


class SharedCfsCduTests(unittest.TestCase):
    def event(self,address=26,value=1):
        return dict(at=0,computer='LM',action='shared_cdu',address=address,value=value)
    def test_all_axes_both_directions(self):
        for address,port in ((26,1),(27,0),(28,2)):
            for count in (-1,1):
                b=Bridge();apply_event(b,self.event(address,count))
                self.assertEqual(b.calls,[('LM','pulse',address,1 if count>0 else 3),
                    ('AGS','ags_packet',port,count&0o777777)])
    def test_inhibited_and_missing_telemetry_deliver_nothing(self):
        for state in ({'channel12':0o20},{}):
            b=Bridge();b.states['LM']['state']=state
            with self.assertRaises((ValueError,KeyError)):apply_event(b,self.event())
            self.assertEqual(b.calls,[])
    def test_first_failure_does_not_send_second_or_retry(self):
        b=Bridge(fail='LM')
        with self.assertRaises(ValueError):apply_event(b,self.event())
        self.assertEqual(len(b.calls),1)
    def test_duplicates_raw_conflicts_and_batch_rejected(self):
        p=dict(name='shared',duration=.04,events=[self.event()],checks=[
            dict(at=.02,computer='LM',path=['state','cdu',0],equals=1)])
        validate(p)
        cases=[]
        q=copy.deepcopy(p);q['events'].append(self.event());cases.append(q)
        q=copy.deepcopy(p);q['events'][0]['value']=2;cases.append(q)
        q=copy.deepcopy(p);q['events'].append(dict(at=.02,computer='AGS',action='ags_packet',address=0,value=1));cases.append(q)
        for q in cases:
            with self.assertRaises(ValueError):validate(q)


if __name__=='__main__':unittest.main()

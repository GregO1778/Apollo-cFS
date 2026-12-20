"""Corruption tests against the first frozen capture, without modifying evidence."""
import json,unittest
from itertools import islice
from transient_audit import BASE,records,stream,timing,config

class TransientAuditTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.folder=BASE.parents[2]/'r13-20261213'
        cls.trace=list(islice(records(cls.folder/'coarse.bin'),100))
        cls.cfg=config('coarse',json.loads((cls.folder/'protocol.json').read_bytes()))['escape']

    def test_broken_samples(self):
        for field,bad,why in [(0,0,'substep'),(1,1,'substep'),(2,123,'Mass'),(3,-1,'Mass'),
                              (5,0,'impulse'),(6,0,'impulse'),(7,1,'Canard'),(14,4,'Attitude'),
                              (18,float('nan'),'Invalid'),(22,1,'center')]:
            rows=list(self.trace)
            row=list(rows[80])
            row[field]=bad
            rows[80]=tuple(row)
            with self.subTest(field=field),self.assertRaisesRegex(ValueError,why):
                stream(rows,[],self.cfg,17.25,28.26,54)

    def test_lost_and_duplicate_samples(self):
        for rows in (self.trace[:5]+self.trace[6:],self.trace[:5]+self.trace[4:]):
            with self.assertRaisesRegex(ValueError,'substep'):
                stream(rows,[],self.cfg,17.25,28.26,54)

    def test_channel_and_decision(self):
        p=json.loads((self.folder/'coarse.json').read_bytes())['plant']
        timing(p,self.cfg)
        for obj,key,bad in [(p['escape']['power']['channels']['2'],'fired_at',18.),
                            (p['escape']['canard']['power']['channels']['1'],'commanded_at',27.),
                            (p['escape']['tower_jettison'],'requested',True),
                            (p['escape']['events'][0],'seconds',16.)]:
            value=obj[key]
            obj[key]=bad
            with self.assertRaises(ValueError):timing(p,self.cfg)
            obj[key]=value


    def test_exact_release_epoch_corruption(self):
        import transient_audit
        from unittest.mock import patch
        # Change only the recorded boundary state. Preserve the mechanics ledger.
        run=json.loads((self.folder/'early.json').read_bytes())
        run['rows'][0]['velocity'][0]+=1
        original=json.loads
        def load(raw):
            if len(raw)>1000000:return run
            return original(raw)
        with patch.object(transient_audit.json,'loads',load),self.assertRaisesRegex(ValueError,'Release state mismatch'):
            transient_audit.check(self.folder,'early')

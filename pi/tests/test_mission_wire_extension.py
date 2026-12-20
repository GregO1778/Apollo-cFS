import unittest
from test_mission_wire_history import header,frame
from boundary_recording import checksum
from mission_wire_history import CLOCKS
from mission_wire_extension import extend


def row(i,kind,prev,**kw):
    r=dict(index=i,kind=kind,previous_sha256=prev,state=dict(session_id='test',**kw))
    return dict(r,sha256=checksum(r))


class ExtensionTests(unittest.TestCase):
    def setUp(self):
        self.old=row(2,'end','a'*64,sequence=1,cycles=dict.fromkeys(CLOCKS,1),output_writes=dict.fromkeys(CLOCKS,1))
        self.b=row(2,'barrier','a'*64,sequence=2,cycles=dict.fromkeys(CLOCKS,2),all_computers_paused=True,
                   capture_drained=dict.fromkeys(CLOCKS,True),frames={k:[frame(2,2)] for k in CLOCKS})
        self.end=row(3,'end',self.b['sha256'],sequence=2,cycles=dict.fromkeys(CLOCKS,2),output_writes=dict.fromkeys(CLOCKS,2))

    def test_success(self):
        seen=[]
        report=extend(header(),self.old,self.old['sha256'],[self.b,self.end],seen.append)
        self.assertEqual(report['added_frames'],dict.fromkeys(CLOCKS,1))
        self.assertEqual(report['added_barriers'],1)
        self.assertEqual(len(seen),1)

    def test_lost_or_reordered(self):
        for rows in [[],[self.b],[self.end],[self.b,self.b],[self.b,self.end,self.end]]:
            with self.assertRaises(ValueError):
                extend(header(),self.old,self.old['sha256'],rows,lambda r:None)

    def test_changed_hash(self):
        for old in [self.old['sha256'],'b'*64]:
            self.b['state']['frames']['CM'][0]['value']=3
            with self.assertRaises(ValueError):extend(header(),self.old,old,[self.b,self.end],lambda r:None)

    def test_unreported_write(self):
        self.end['state']['output_writes']['AGS']+=1
        del self.end['sha256']
        self.end['sha256']=checksum(self.end)
        with self.assertRaisesRegex(ValueError,'reconcile'):
            extend(header(),self.old,self.old['sha256'],[self.b,self.end],lambda r:None)

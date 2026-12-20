import io,json,tempfile,unittest
from wire_prefix_guard import PrefixGuard
from mission_wire_relay import Sender,receive
from mission_wire_history import CLOCKS,PROGRAMS

def record(session,change=0,count=5):
 sources={k:dict(program=PROGRAMS[k],clock_seconds=list(v),image_sha256='1'*64,engine_sha256='2'*64,definitions_sha256='3'*64) for k,v in CLOCKS.items()}
 header=dict(session_id=session,sequence=0,format='apollo-wire-history-v1',sources=sources,
             initial_cycles=dict.fromkeys(CLOCKS,0),initial_writes=dict.fromkeys(CLOCKS,0))
 buf=io.BytesIO()
 sender=Sender(buf,header,65536,segment_bytes=2048)
 for i in range(1,count+1):
    sender.append(i,dict.fromkeys(CLOCKS,i),{k:[dict(sequence=i,cycle=i,address=1,value=7+int(i==change))] for k in CLOCKS},dict.fromkeys(CLOCKS,True))
 sender.finish(dict.fromkeys(CLOCKS,count))
 return buf.getvalue()

class Guard(unittest.TestCase):
 def setUp(self):
  self.directory=tempfile.TemporaryDirectory()
  self.addCleanup(self.directory.cleanup)
  chain=json.loads(record('old').splitlines()[3])['sha256']
  self.guard=PrefixGuard(dict(complete=False,output_counts_reconciled=False,ledger=dict(barriers=3),final_chain=chain),'old')
 def check(self,*args):
  return receive(io.BytesIO(record(*args)),self.directory.name,65536,2048,lambda:True,prefix_guard=self.guard)
 def test_matching_fresh_run(self):
  _,result=self.check('fresh')
  self.assertTrue(self.guard.matched)
  self.assertEqual(result['barriers'],5)
 def test_changed_prefix(self):
  with self.assertRaisesRegex(ValueError,'diverged'):self.check('fresh',2)
 def test_short(self):
  with self.assertRaises(ValueError):self.check('fresh',0,2)
 def test_repeat_session(self):
  with self.assertRaises(ValueError):self.check('old')
 def test_new_tail_permitted(self):
  self.check('fresh',4)

 def test_guard_cannot_be_reused(self):
  self.check('fresh')
  with self.assertRaisesRegex(ValueError,'Fresh prefix guard'):self.check('different',1)

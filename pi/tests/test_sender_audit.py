import json, unittest
from as512_sender_audit import reconcile_stream
from as512_interrupted_transmissions import listing, instruction, table_sender

class SenderAudit(unittest.TestCase):
 def test_interrupted_without_observer(self):
  frames=[dict(sequence=i+1,address=port,value=0,cycle=i+1) for i,port in enumerate([6,0o10,0o410])]
  with self.assertRaisesRegex(ValueError,'Missing instruction'):
   reconcile_stream([json.dumps([1,frames]).encode()],{},1,3)
 def test_loss(self):
  for rows,n in [([],1),([b'[2,[]]'],2),([b'[1,[]]'],2)]:
   with self.assertRaises(ValueError):reconcile_stream(rows,{},n,0)
 def test_table_opcode_and_return(self):
  s=listing()
  f=dict(address=0o404,cycle=15,value=22,sequence=2)
  hop=1|(3<<2)|(0o46<<7)
  a=dict(hop=hop,start=14,end=15,output=True,instruction=instruction(s[3711]),acc=22)
  b=dict(hop=(0o10<<2)|(1<<6)|(0o164<<7),end=14,next=hop,instruction=instruction(s[13005]),acc=22)
  x=table_sender(f,0,a,b,s)
  self.assertFalse(x['mode_matches'])
  self.assertIsNone(x['value'])
  for key in ('instruction','acc','end','hop'):
   with self.assertRaises(ValueError):table_sender(f,0,dict(a,**{key:0}),b,s)

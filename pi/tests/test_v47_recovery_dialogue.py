import unittest
from v47_recovery_dialogue import enter,readback
class Crew:
 def __init__(self):self.sequence=0;self.keys=[]
 def key(self,key):self.keys.append(key)
 def advance(self,dt):self.sequence+=1
class DialogueTests(unittest.TestCase):
 def test_waits_for_actual_prompt_before_returning(self):
  c=Crew();r=enter(c,lambda:dict(verb='06' if c.sequence>=3 else '25',noun='16',registers=[]));self.assertEqual(c.sequence,3);self.assertTrue(r['passed']);self.assertEqual(c.keys,['KEY REL','VERB','4','7','ENTER'])
 def test_unavailable_prompt_rejects_without_data_entry(self):
  c=Crew()
  with self.assertRaises(ValueError):enter(c,lambda:dict(verb='25',noun='  ',registers=[]))
  self.assertEqual(c.sequence,500);self.assertNotIn('+',c.keys);self.assertEqual(c.keys.count('KEY REL'),2)
 def test_readback_requires_noun_verb_and_all_registers(self):
  for bad in (dict(verb='25',noun='16',registers=['+00000']*3),dict(verb='06',noun='17',registers=['+00000']*3),dict(verb='06',noun='16',registers=['+00000','+00000','+00001'])):
   c=Crew()
   with self.assertRaises(ValueError):readback(c,lambda:bad,['+00000']*3)
  self.assertEqual(readback(Crew(),lambda:dict(verb='06',noun='16',registers=['+00000']*3),['+00000']*3)['verb'],'06')
if __name__=='__main__':unittest.main()

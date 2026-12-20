import copy,itertools,unittest
from ags_ces_contacts import feedback
class FeedbackFaultTests(unittest.TestCase):
 def test_1536_polarity_truth_and_unowned_bit_combinations(self):
  masks={'followup':0o40000,'auto':0o20000,'dps_on':0o10000,'aps_on':0o4000,'abort':0o2000,'abort_stage':0o1000};count=0
  for name,fault,engine,ascent,selected,auto,abort,stage,prior in itertools.product(masks,('stuck_asserted','stuck_deasserted'),*((False,True),)*6,(0,0o777777)):
   ch=(0o77777 if selected else 0o76777)&(~1 if abort else 0o77777)&(~0o10 if stage else 0o77777);lm=dict(channel30=ch,input31=0o77777)
   truth={'followup':not selected,'auto':auto,'dps_on':engine and not ascent,'aps_on':engine and ascent,'abort':abort,'abort_stage':stage};truth[name]=fault=='stuck_asserted'
   word=feedback(prior,lm,engine,ascent,'auto' if auto else 'attitude_hold',{name:fault})
   for contact,mask in masks.items():self.assertEqual(not bool(word&mask),truth[contact])
   self.assertEqual(word&~0o77000,prior&~0o77000);count+=1
  self.assertEqual(count,1536)
 def test_invalid_faults_rejected_without_changing_inputs(self):
  lm=dict(channel30=0o77777,input31=0o77777);before=copy.deepcopy(lm)
  for f in ([],{'unknown':'stuck_asserted'},{'aps_on':True},{'aps_on':'normal'}):
   with self.assertRaises(ValueError):feedback(0o777777,lm,True,True,'auto',f)
   self.assertEqual(lm,before)
 def test_asserted_status_cannot_modify_physical_truth(self):
  lm=dict(channel30=0o77777,input31=0o77777);f={'aps_on':'stuck_asserted'};before=copy.deepcopy((lm,f))
  self.assertFalse(feedback(0o777777,lm,False,True,'auto',f)&0o4000)
  self.assertEqual((lm,f),before)
if __name__=='__main__':unittest.main()

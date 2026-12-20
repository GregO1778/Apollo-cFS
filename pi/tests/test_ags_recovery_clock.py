import copy,unittest
from ags_recovery_clock import correction,decode
class RecoverySoftwareClockTests(unittest.TestCase):
 def observations(self):return [dict(physical_seconds=100.,sequence=4990,words=[49,91750],prior=dict(physical_seconds=99.98,sequence=4989,words=[48,91750])),dict(physical_seconds=102.,sequence=5090,words=[50,91750],prior=dict(physical_seconds=101.98,sequence=5089,words=[49,91750]))]
 def test_startup_loss_is_included_without_changing_original_clock(self):
  rows=self.observations();before=copy.deepcopy(rows);p=correction(rows,.2,0)
  self.assertEqual(p['seconds'],.6);self.assertEqual(p['registers'],['+00000','+00000','+00060']);self.assertEqual(rows,before)
 def test_negative_and_zero_clock_origins(self):
  for shift,expected in ((1,-1.4),(0,.6)):
   rows=self.observations()
   for row in rows:
    row['words'][0]+=shift;row['prior']['words'][0]+=shift
   self.assertEqual(correction(rows,.2,0)['seconds'],expected)
   if expected<0:self.assertEqual(correction(rows,.2,0)['registers'],['-00000','-00000','-00140']);self.assertEqual(correction(rows,.2,0)['keys'],'V25E+00000E+00000E-00140E')
  rows=self.observations()
  for row in rows:
   row['words'][0]+=1;row['prior']['words'][0]+=1;row['words'][1]=0;row['prior']['words'][1]=0
  self.assertEqual(correction(rows,.2,0)['seconds'],0)
 def test_word_format_and_signed_decode(self):
  self.assertEqual(decode([1,65536]),3);self.assertEqual(decode([262143,65536]),-1)
  for words in ([],[1],[True,0],[262144,0],[-1,0],[0,1.5]):
   with self.subTest(words=words),self.assertRaises(ValueError):decode(words)
 def test_frozen_or_fast_clock_rejected(self):
  for words in ([49,91750],[50,0]):
   rows=self.observations();rows[1]['words']=words
   with self.subTest(words=words),self.assertRaises(ValueError):correction(rows,.2,0)
 def test_missing_stale_or_off_schedule_observations_rejected(self):
  for kind in ('missing','time','sequence','outage','nonfinite'):
   rows=self.observations();outage=.2
   if kind=='missing':rows.pop()
   if kind=='time':rows[0]['physical_seconds']-=.02
   if kind=='sequence':rows[1]['sequence']+=1
   if kind=='outage':outage=.4
   if kind=='nonfinite':rows[1]['physical_seconds']=float('nan')
   with self.subTest(kind=kind),self.assertRaises(ValueError):correction(rows,outage,0)
if __name__=='__main__':unittest.main()

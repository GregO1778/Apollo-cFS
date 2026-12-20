import copy,unittest
from agc_downlink_history import Definitions,Framer,sp,dp,value

def field(fmt='FMT_DP',custom='',index=10,scale=1):return dict(format=fmt,custom=custom,index=index,scale=scale)
def words(identifier=0o77774):return [identifier,0o77340]+[0]*198
def feed(f,channel,word,cycle=None):return f.consume(dict(address=channel,value=word,cycle=f.cycle+1 if cycle is None else cycle,sequence=f.sequence+1))
def transmit(f,data):
    result=None
    for index,w in enumerate(data):
        if not index%2:feed(f,0o13,0 if index in ((0,) if len(data)==260 else (0,100)) else 0o100)
        r=feed(f,0o34 if index%2==0 else 0o35,w)
        if r is not None:result=r
    return result

class DownlinkHistoryTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.cm=Definitions('Artemis072');cls.lm=Definitions('Luminary210')
 def test_pinned_program_lists_and_all_source_formats_decode(self):
  self.assertEqual(sum(len(s['fields']) for d in (self.cm,self.lm) for s in d.lists.values()),1436)
  for d in (self.cm,self.lm):
   for identifier,spec in d.lists.items():
    r=d.decode(words(identifier));self.assertEqual(len(r['fields']),len(spec['fields']));self.assertEqual(r['kind'],'known_list')
    self.assertTrue(all(f['value'] is not None or f['decode_error'] for f in r['fields']))
 def test_independent_binary_sign_and_scale_examples(self):
  self.assertEqual(sp(8192),.5);self.assertEqual(sp(0o77777^8192),-.5)
  self.assertEqual(dp(8192,4096),.5+1/65536);self.assertEqual(dp(0o77777^8192,0o77777^4096),-.5-1/65536)
  data=words();data[2]=8192;r=self.cm.decode(data);rn=next(f for f in r['fields'] if f['name']=='RN')
  self.assertEqual(rn['value'],268435456);self.assertEqual(rn['units'],'m')
 def test_raw_decimal_unsigned_and_trunnion_twos_complement_are_distinct(self):
  data=words();data[10]=0o77777;data[11]=1
  self.assertEqual(value(field('FMT_DEC'),data)[0],32767)
  self.assertEqual(value(field('FMT_2DEC'),data)[0],32767*32768+1)
  self.assertEqual(value(field('FMT_USP',scale=2),data)[0],32767/16384)
  self.assertEqual(value(field('FMT_2OCT'),data)[0],'7777700001')
  self.assertAlmostEqual(value(field(custom='FormatOTRUNNION'),data)[0],19.7754-45/16384)
 def test_custom_context_and_nonadjacent_epoch(self):
  data=words();data[10]=8192;data[11]=1;data[14]=4096
  self.assertEqual(value(field(custom='FormatEpoch'),data)[0],.5+1/65536)
  self.assertEqual(value(field(custom='FormatRrRange'),data)[0],.5*9.38)
  data[126]=4;self.assertEqual(value(field(custom='FormatRrRange'),data)[0],.5*75.04)
  data[76]=0o4000;self.assertEqual(value(field(custom='FormatEarthOrMoonSP',scale=16),data)[0],2.)
 def test_original_integer_earth_moon_scale(self):
  data=words();data[10]=8192;data[76]=0o4000;data[84]=0o2000
  for name in ('FormatEarthOrMoonSP','FormatEarthOrMoonDP'):
   self.assertEqual(value(field(custom=name,scale=1),data)[0],0)
   self.assertEqual(value(field(custom=name,scale=7),data)[0],.5)
 def test_missing_tvc_scale_is_explicit_not_arbitrary_unity(self):
  data=words();data[10]=8192;data[84]=0o40000;data[162]=0o20000
  v,reason=value(field(custom='FormatAdotsOrOga'),data);self.assertIsNone(v);self.assertIn('lacks',reason)
  data[87]=0o400;self.assertEqual(value(field(custom='FormatAdotsOrOga'),data)[0],3.125)
 def test_two_independent_computers_keep_complete_lists_and_clocks(self):
  a=Framer(self.cm);b=Framer(self.lm)
  ra=transmit(a,words());rb=transmit(b,words(0o77772))
  self.assertEqual(ra['program'],'Artemis072');self.assertEqual(rb['program'],'Luminary210');self.assertEqual(ra['raw_words'],words());self.assertEqual(a.status()['pending_words'],0);self.assertGreater(ra['end_cycle'],ra['start_cycle'])
 def test_unknown_list_and_dump_retain_raw_words(self):
  f=Framer(self.cm);r=transmit(f,words(123));self.assertEqual(r['kind'],'unknown_list');self.assertEqual(r['fields'],[])
  data=[0o1777,0o437]+[0]*258;r=transmit(f,data);self.assertEqual(r['kind'],'erasable_dump');self.assertEqual(r['raw_words'],data)
 def test_abort_sync_and_resynchronization_are_accounted(self):
  f=Framer(self.cm);feed(f,0o34,0o77774);feed(f,0o35,0)
  self.assertEqual(f.status()['aborted_lists'],1);self.assertEqual(f.status()['orphan_words'],1)
  feed(f,0o34,0o77774);feed(f,0o35,0o77340);feed(f,0o13,0o100);feed(f,0o34,1);feed(f,0o35,2)
  r=transmit(f,words());self.assertEqual(r['kind'],'known_list');self.assertEqual(f.status()['aborted_lists'],2);self.assertEqual(f.status()['discarded_words'],5)
 def test_lost_raw_frame_or_future_reversal_fails_without_advancing(self):
  f=Framer(self.cm);feed(f,0o10,0);before=f.status()
  for frame in [dict(address=0o34,value=0,cycle=2,sequence=3),dict(address=0o34,value=0,cycle=0,sequence=2),dict(address=0o34,value=32768,cycle=2,sequence=2)]:
   with self.assertRaises(ValueError):f.consume(frame)
   self.assertEqual(f.status(),before)
 def test_incomplete_lists_and_unspecified_units_are_never_invented(self):
  f=Framer(self.cm);feed(f,0o34,0o77774);self.assertEqual(f.status()['pending_words'],1);self.assertEqual(f.status()['completed_lists'],0)
  r=self.cm.decode(words());self.assertGreater(r['unspecified_units'],0)
  self.assertTrue(all(x['units'] is None for x in r['fields'] if not x['physical_units_known']))
  with self.assertRaises(ValueError):self.cm.decode(words()[:-1])

if __name__=='__main__':unittest.main()

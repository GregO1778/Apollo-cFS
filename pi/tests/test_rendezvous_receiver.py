import copy,math,unittest
from rendezvous_receiver import RendezvousReceiver,echo_observables,C,TONES

def config():
 return dict(frequency_per_rate_hz_per_m_s=65.,carrier_time_constant_s=.1,carrier_slew_hz_s=1e6,capture_hz=100000.,lock_error_hz=.01,acquisition_seconds=.04,phase_consistency_cycles=.01,minimum_range_m=24.384,maximum_range_m=740000.,provenance='Engineering qualification estimate; TN D-6849 three tone frequencies only')
def run(r,distance=10000.,rate=0.,start=0.,count=101,**kw):
 p,f=echo_observables(distance,rate,65.)
 for i in range(count):out=r.measure(start+i*.02,p,f,signal_good=True,**kw)
 return out
class ReceiverTests(unittest.TestCase):
 def test_phase_range_decoding_across_all_ambiguities(self):
  for distance in (24.384,100.,731.9,732.,23421.,23422.,50000.,200000.,739999.):
   r=RendezvousReceiver(config());p=[(distance/(C/(2*f)))%1 for f in (200.,6400.,204800.)]
   for t in (0,.02,.04):o=r.measure(t,p,0.,signal_good=True)
   self.assertTrue(o['good'],distance);self.assertAlmostEqual(o['range_m'],distance,places=7)
 def test_coarse_phase_wrap_retains_valid_short_range(self):
  # Negative phase noise crosses zero on the coarse tone at short range.
  # The resulting range remains near 100 m, not one coarse period away.
  for sign in (-1,1):
   r=RendezvousReceiver(config());phases=[(2*f*100./299792458.+sign*.009)%1 for f in (200.,6400.,204800.)]
   for t in (0.,.02,.04):o=r.measure(t,phases,0.,signal_good=True)
   self.assertTrue(o['good']);self.assertAlmostEqual(o['range_m'],100.+sign*.009*299792458./409600.,places=7)
 def test_coarse_wrap_does_not_bypass_minimum_range(self):
  r=RendezvousReceiver(config());phases=[(2*f*25./299792458.-.009)%1 for f in (200.,6400.,204800.)]
  for t in (0.,.02,.04):o=r.measure(t,phases,0.,signal_good=True)
  self.assertFalse(o['good']);self.assertIsNone(o['range_m'])
 def test_frequency_lag_matches_independent_exponential(self):
  r=RendezvousReceiver(config());p=[.1,.2,.4]
  # Use consistent phases, but independent analytical frequency expectation.
  p,_=echo_observables(10000.,0.,65.)
  for i in range(51):o=r.measure(i*.02,p,650.,signal_good=True)
  self.assertAlmostEqual(o['carrier_estimate_hz'],650*(1-math.exp(-10)),places=10)
 def test_velocity_sign_and_lock_dwell(self):
  for rate in (-500.,-1.,0.,1.,500.):
   o=run(RendezvousReceiver(config()),rate=rate,count=121)
   self.assertTrue(o['good']);self.assertAlmostEqual(o['range_rate_m_s'],rate,places=6)
 def test_slew_limit_prevents_instantaneous_frequency_jump(self):
  c=config();c['carrier_slew_hz_s']=10.;r=RendezvousReceiver(c);p,_=echo_observables(10000,0,65)
  r.measure(0,p,1000.,signal_good=True);o=r.measure(.02,p,1000.,signal_good=True)
  self.assertAlmostEqual(o['carrier_estimate_hz'],.2);self.assertFalse(o['good'])
 def test_signal_loss_requires_fresh_dwell(self):
  r=RendezvousReceiver(config());self.assertTrue(run(r,count=4)['good']);p,f=echo_observables(10000,0,65)
  self.assertFalse(r.measure(.08,p,f,signal_good=False)['good'])
  self.assertFalse(r.measure(.1,p,f,signal_good=True)['good']);r.measure(.12,p,f,signal_good=True)
  self.assertTrue(r.measure(.14,p,f,signal_good=True)['good'])
 def test_power_loss_clears_frequency_and_dwell(self):
  r=RendezvousReceiver(config());self.assertTrue(run(r,rate=1.)['good']);p,f=echo_observables(10000,1,65)
  o=r.measure(2.02,p,f,signal_good=True,powered=False);self.assertFalse(o['good']);self.assertEqual(o['carrier_estimate_hz'],0)
  self.assertFalse(r.measure(2.04,p,f,signal_good=True)['good'])
 def test_detected_slips_and_each_failed_tone_invalidate(self):
  for flags in ([False,True,True],[True,False,True],[True,True,False]):
   r=RendezvousReceiver(config());self.assertTrue(run(r,count=4)['good']);p,f=echo_observables(10000,0,65)
   self.assertFalse(r.measure(.08,p,f,signal_good=True,tone_valid=flags)['good'])
  r=RendezvousReceiver(config());run(r,count=4);p,f=echo_observables(10000,0,65)
  self.assertFalse(r.measure(.08,p,f,signal_good=True,cycle_slip=True)['good']);self.assertEqual(r.slips,1)
 def test_inconsistent_phase_and_capture_envelope_rejected(self):
  r=RendezvousReceiver(config());p,f=echo_observables(10000,0,65,phase_errors=(0,.4,0))
  self.assertFalse(r.measure(0,p,f,signal_good=True)['good'])
  p,f=echo_observables(10000,0,65);self.assertFalse(r.measure(.02,p,100001,signal_good=True)['good'])
 def test_fine_phase_error_has_independent_range_error(self):
  r=RendezvousReceiver(config());p,f=echo_observables(10000,0,65,phase_errors=(0,0,.001))
  for t in (0,.02,.04):o=r.measure(t,p,f,signal_good=True)
  self.assertTrue(o['good']);self.assertAlmostEqual(o['range_m']-10000,.001*C/(2*204800),places=7)
 def test_invalid_observation_does_not_mutate(self):
  r=RendezvousReceiver(config());run(r,count=1);before=r.snapshot();p,f=echo_observables(10000,0,65)
  for kw in [dict(seconds=-1),dict(seconds=.1),dict(phases=[1,0,0]),dict(frequency=float('nan')),dict(powered=1),dict(tone_valid=[True])]:
   args=dict(seconds=.02,phases=p,frequency=f,signal_good=True);args.update(kw)
   with self.assertRaises(ValueError):r.measure(**args)
   self.assertEqual(r.snapshot(),before)
 def test_extreme_parameters_and_echo_overflow_are_rejected(self):
  for key,value in [('frequency_per_rate_hz_per_m_s',1e-300),('carrier_time_constant_s',1e-300),('capture_hz',1e300)]:
   c=config();c[key]=value
   with self.assertRaises(ValueError):RendezvousReceiver(c)
  with self.assertRaises(ValueError):echo_observables(10000,1e308,65.)
 def test_range_ambiguity_is_explicit(self):
  c=config();c['maximum_range_m']=C/400
  with self.assertRaises(ValueError):RendezvousReceiver(c)
  # Integer cycles are unobservable in wrapped phase. Do not claim detection.
  p,f=echo_observables(10000,0,65);q,_=echo_observables(10000+C/400,0,65)
  for a,b in zip(p,q):self.assertAlmostEqual(a,b,places=10)
if __name__=='__main__':unittest.main(verbosity=2)

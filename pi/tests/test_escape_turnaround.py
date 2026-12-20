import copy,math,unittest
from escape_turnaround import EscapeTurnaround
from escape_canard import EscapeCanard
from test_escape_canard import configuration as canard,body,air
from saturn_atmosphere import SaturnAtmosphere

def configuration():return dict(maximum_angle_deg=5.,maximum_rate_rad_s=.05,hold_s=.1,minimum_airspeed_m_s=1.,provenance='Explicit engineering simulated-crew decision, not historical procedure')
class TurnaroundTests(unittest.TestCase):
 def feed(self,m,t,**kw):
  args=dict(attitude=[0.,0.,0.,1.],rate=[0.,0.,0.],air_velocity=[10.,0.,0.],burnout=True,canard_deployed=True);args.update(kw);return m.observe(t,**args)
 def test_full_continuous_hold_required(self):
  m=EscapeTurnaround(configuration())
  for i in range(5):self.assertFalse(self.feed(m,i*.02))
  self.assertTrue(self.feed(m,.1));self.assertEqual(m.qualified_at,.1)
 def test_gap_or_excursion_restarts_dwell(self):
  for failure in ('gap','angle','rate','speed','motor','canard'):
   m=EscapeTurnaround(configuration());self.feed(m,0.);self.feed(m,.02)
   kw={'angle':{'attitude':[1.,0.,0.,0.]},'rate':{'rate':[.051,0.,0.]},'speed':{'air_velocity':[0.,0.,0.]},'motor':{'burnout':False},'canard':{'canard_deployed':False}}.get(failure,{})
   self.assertFalse(self.feed(m,.06 if failure=='gap' else .04,**kw))
   self.assertFalse(self.feed(m,.08));self.assertFalse(self.feed(m,.1));self.assertIsNone(m.qualified_at)
 def test_invalid_observations_are_atomic(self):
  m=EscapeTurnaround(configuration());self.feed(m,0.);before=m.snapshot()
  for t,kw in [(0.,{}),(float('nan'),{}),(.02,{'burnout':1}),(.02,{'rate':[float('inf'),0,0]}),(.02,{'attitude':[0,0,0,0]})]:
   with self.assertRaises(ValueError):self.feed(m,t,**kw)
   self.assertEqual(m.snapshot(),before)
 def test_air_relative_vector_controls_attitude_gate(self):
  m=EscapeTurnaround(configuration());self.assertFalse(self.feed(m,0.,air_velocity=[-10.,0,0]));self.assertEqual(m.observations[-1]['angle_deg'],180.)
 def test_limit_validation(self):
  for key,value in [('hold_s',0.),('maximum_angle_deg',90.),('maximum_rate_rad_s',True),('minimum_airspeed_m_s',float('nan'))]:
   c=configuration();c[key]=value
   with self.assertRaises(ValueError):EscapeTurnaround(c)
 def test_optional_normal_flow_law_is_dissipative_and_analytical(self):
  c=canard();c['surfaces'][0]['normal_force_model']='linear_normal_flow';m=EscapeCanard(c);b=body();b.velocity=[30.,10.,0.];b.seconds=.06;m.wrench(b,.02,0.,SaturnAtmosphere(air()));b.seconds=.08
  f,t=m.wrench(b,.02,0.,SaturnAtmosphere(air()))
  self.assertAlmostEqual(f[1],-.5*.1*math.sqrt(1000)*10.);self.assertLess(sum(x*y for x,y in zip(f,b.velocity)),0.)
  self.assertAlmostEqual(t[2],2*f[1])
 def test_default_law_unchanged_and_unknown_law_rejected(self):
  b=body();b.seconds=.06;m=EscapeCanard(canard());m.wrench(b,.02,0.,SaturnAtmosphere(air()));b.seconds=.08;f,t=m.wrench(b,.02,0.,SaturnAtmosphere(air()));self.assertAlmostEqual(f[1],-5.)
  c=canard();c['surfaces'][0]['normal_force_model']='unknown'
  with self.assertRaises(ValueError):EscapeCanard(c)
 def test_transaction_retains_append_only_evidence_but_not_mutable_state(self):
  from saturn_flight import SaturnFlight
  from test_escape_recovery import configuration as vehicle
  c=vehicle();c['escape']['tower_jettison']['simulated_crew_delay_s']=None;c['escape']['tower_jettison']['simulated_crew_qualification']=configuration()
  p=SaturnFlight(c);q=p.escape.jettison.qualification;self.feed(q,0.);other=p._transaction_copy();self.feed(other.escape.jettison.qualification,.02)
  self.assertEqual(len(q.observations),1);self.assertEqual(len(other.escape.jettison.qualification.observations),2)
  snap=q.snapshot();snap['observations'][0]['angle_deg']=999.;self.assertEqual(q.observations[0]['angle_deg'],0.)
  deep=copy.deepcopy(p);deep.escape.jettison.qualification.observations[0]['angle_deg']=888.;self.assertEqual(q.observations[0]['angle_deg'],0.)
if __name__=='__main__':unittest.main()

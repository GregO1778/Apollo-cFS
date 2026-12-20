import copy,math,unittest
from ags_orbit_acceptance import assess
class OrbitalAbortTests(unittest.TestCase):
 def record(self):
  r=95000*64*.3048;a=102400*64*.3048;rd=312*.3048/16
  v=dict(position_m=[r,0,0],velocity_m_s=[rd,math.sqrt(4.9028e12*(2/r-1/a)-rd**2),0],fuel_kg=2000.,rcs=dict(fuel_kg=240.),ascent_engine=dict(average_thrust_n=0.),flight_services=dict(aps_pressurized=True,guidance_power_available=True))
  row=dict(seconds=45.,vehicle=v,ags_ports=[0]*16+[0o776775],target_words=dict(AL=102400,RF=95000,RFDOT=312,S10=0))
  before=copy.deepcopy(row);before['seconds']=44.8;before['ags_ports'][16]=0o775775
  after=copy.deepcopy(row);after['seconds']=60.
  return [before,row,after]
 def test_independent_orbital_energy_and_radial_targets(self):
  r=self.record();self.assertTrue(assess(r)['passed']);r[1]['vehicle']['velocity_m_s'][1]+=3.;self.assertFalse(assess(r)['passed'])
 def test_starvation_and_power_loss_cannot_pass(self):
  for key,value in [('fuel_kg',0.),('rcs',dict(fuel_kg=0.)),('flight_services',dict(aps_pressurized=False,guidance_power_available=True)),('flight_services',dict(aps_pressurized=True,guidance_power_available=False))]:
   r=self.record();r[1]['vehicle'][key]=value;self.assertFalse(assess(r)['passed'])
 def test_missing_cutoff_or_coast_or_raw_targets_rejected(self):
  r=self.record();r[1]['target_words']['AL']=True;self.assertFalse(assess(r)['passed'])
  r=self.record();self.assertFalse(assess(r[:1])['passed']);self.assertFalse(assess(r[:2])['passed'])
 def test_invalid_orbital_mode_rejected_before_initialization(self):
  from ags_powered_abort import execute
  for kw in (dict(orbital=True),dict(orbital=True,duration=600,return_pgns=True),dict(orbital=True,duration=600,case='no-ullage')):
   with self.assertRaises(ValueError):execute(None,{},**kw)
if __name__=='__main__':unittest.main()

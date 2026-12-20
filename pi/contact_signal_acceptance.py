"""Synthetic contact/receiver diagnostic through original AGC instructions."""
import json,hashlib,tempfile,argparse
from pathlib import Path
from lunar_environment import LunarEnvironment,RADIUS
from ascent_acceptance import image_bytes

def configuration():
 return dict(altitude_m=3.05,vertical_m_s=-.5,dry_mass_kg=2500,fuel_kg=0,armed=False,body_rate_rad_s=[0,0,.1],
  rigid_body=dict(inertia_kg_m2=[[5000,0,0],[0,5000,0],[0,0,5000]],external_body_torque_nm=[0,0,0],thrust_lever_body_m=[0,0,0],provenance='Synthetic contact test'),
  landing_gear=dict(feet_body_m=[[-2,-2,-3],[-2,2,-3],[2,-2,-3],[2,2,-3]],stiffness_n_m=10000,damping_n_s_m=1500,friction_coefficient=0,friction_transition_m_s=.1,maximum_stroke_m=1,surface_rotation_rad_s=[0,0,0],owner='retained',provenance='Synthetic contact test'),
  radar=dict(target_position_m=[1000,0,RADIUS+3.05],rendezvous_acquisition=dict(boresight_body=[1,0,0],capture_half_angle_deg=20,acquisition_seconds=.04,maximum_range_m=750060,calibration_source='Synthetic pointing test',
   signal=dict(frequency_hz=9792e6,transponder_eirp_dbm=-35,receiver_gain_dbi=32,noise_figure_db=10,noise_temperature_k=290,bandwidth_hz=1000,minimum_signal_dbm=-122,acquire_snr_db=10,track_snr_db=7,beamwidth_deg=4,loss_db=0,minimum_range_m=24.384,provenance='Synthetic EIRP/bandwidth/thresholds; NASA nominal receiver'))))
def procedure():
 return dict(name='Synthetic contact and receive-signal diagnostic',duration=1,events=[dict(at=0,computer='LM',action='input',address=0o16,value=0o20000)],checks=[dict(at=.02,computer='LM',path=['state','channel11'],equals=0o20000)])
def write_fixtures(directory,count=128,gimbal=False,separation=False):
 directory=Path(directory);directory.mkdir(parents=True,exist_ok=True)
 for name,value in [('descent-diagnostic.json',configuration()),('descent-diagnostic-procedure.json',procedure())]:
  (directory/name).write_text(json.dumps(value,indent=2)+'\n',encoding='utf-8')
 (directory/'descent-diagnostic.bin').write_bytes(image_bytes())
def native(configuration_override=None,expect_signal_loss=True):
 from original_runtime import Computer
 c=Computer('Luminary210');model=LunarEnvironment(configuration() if configuration_override is None else configuration_override);trace=[]
 with tempfile.TemporaryDirectory() as d:
  image=Path(d)/'contact.bin';image.write_bytes(image_bytes())
  assert c.lib.cpu_load(str(image).encode())==0
  assert c.lib.cpu_input(0o16,0o20000)==0
  for i in range(50):
   state=c.status();channel=(state['channel33']|0o140)&~(0o40 if model.radar.position==1 else 0o100)
   assert c.lib.cpu_input(0o33,channel)==0
   for r in model.radar_samples():assert c.lib.cpu_radar(r['selection'],r['word'],int(r['good']),int(r['high_scale']))==0
   signals=model.step(.02,0o777777,state)
   for axis,pulses in enumerate(signals['pipa']):
    for _ in range(abs(pulses)):assert c.lib.cpu_pulse(0o37+axis,1 if pulses>0 else 3)==0
   c.advance(.02,ceil_boundary=True)
   trace.append(dict(sequence=i+1,vehicle=model.snapshot(),lm_state=c.status()))
 assert any(t['vehicle']['landing_gear']['last']['force_body_n'][2]>0 for t in trace)
 good=[t['vehicle']['radar']['rendezvous_acquisition']['data_good'] for t in trace]
 assert any(good)
 if expect_signal_loss:assert not good[-1]
 assert model.pipa[2].total>0 and model.position[2]>RADIUS
 return dict(passed=True,contact_signal=True,count=128,gimbal=False,separation=False,diagnostic_image_sha256=hashlib.sha256(image_bytes()).hexdigest(),vehicle=model.snapshot(),trace=trace,lm_state=c.status(),original_flight_program_validated=False,flight_calibration_verified=False)
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--output',required=True,type=Path);a=p.parse_args()
 a.output.write_text(json.dumps(native(),indent=2)+'\n',encoding='utf-8')
 print('PASS: contact forces and weak-return loss across 50 original-engine boundaries')

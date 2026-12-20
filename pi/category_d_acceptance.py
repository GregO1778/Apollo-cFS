"""Synthetic two-axis antenna, cooperative RF and mounted radar diagnostic."""
import argparse,json,math
from pathlib import Path
from terrain_acceptance import configuration as base_configuration
from contact_signal_acceptance import native as base_native,procedure,image_bytes

def configuration():
 c=base_configuration();r=c['radar'];a=r['rendezvous_acquisition']
 r['landing_aperture_body_m']=[0,0,-1];r['rendezvous_aperture_body_m']=[1,0,0];r['target_boresight_inertial']=[-1,0,0]
 a['gimbal']=dict(mount_to_body=[math.sqrt(.5),0,math.sqrt(.5),0],initial_angles_deg=[0,0],limits_deg=[[-80,80],[-60,60]],maximum_rate_deg_s=[15,15],maximum_acceleration_deg_s2=[100,100],natural_frequency_hz=[3,3],damping_ratio=[1,1],provenance='Synthetic gimbal fixture; no Apollo-specific calibration')
 a['dynamics']=dict(slew_rate_deg_s=15,tracking_half_angle_deg=20,loss_seconds=.04,search_rate_deg_s=0,search_half_angle_deg=0)
 a['signal']['pattern']=dict(angle_deg=[0,2,4,20,180],relative_gain_db=[0,-3,-12,-80,-100],provenance='Synthetic response table')
 u={k:v for k,v in a['signal'].items() if k!='pattern'}
 u.update(transponder_eirp_dbm=30,receiver_gain_dbi=0,beamwidth_deg=20)
 a['transponder']=dict(uplink=u,target_pattern=dict(angle_deg=[0,10,90,180],relative_gain_db=[0,-1,-20,-100],provenance='Synthetic target antenna'),reply_eirp_dbm=-35,powered=True,provenance='Synthetic cooperative sensitivity/reply; no tone tracking')
 a['transponder']['timing']=dict(acquisition_seconds=.04,loss_seconds=.02)
 directions=[[.3,0,-1],[-.3,0,-1],[0,.3,-1]]
 r['landing_beams']=dict(position=1,doppler_frequency_hz=10.51e9,reference_range_m=10,
  velocity_beams=[dict(direction_navigation=d,rays=[dict(direction_navigation=[d[0]+dx,d[1]+dy,d[2]],weight=w) for dx,dy,w in [(0,0,.5),(.01,0,.125),(-.01,0,.125),(0,.01,.125),(0,-.01,.125)]]) for d in directions],
  altimeter_rays=[dict(direction_navigation=[0,0,-1],weight=1)],
  minimum_altimeter_return_weight=.001,
  tracker=dict(time_constant_s=.02,maximum_slew_hz_s=1e6,capture_error_hz=1e5,acquisition_seconds=.04,loss_seconds=.02,minimum_return_weight=.001),
  provenance='Synthetic beam quadrature and tracker; nominal transmitter frequency, no unit calibration')
 r['landing_beams']['altimeter_fm']=dict(tracker=dict(r['landing_beams']['tracker']),initial_low_scale=False,provenance='Handbook nominal FM/D1-D2 architecture; synthetic tracking dynamics')
 return c
def write_fixtures(directory,count=128,gimbal=False,separation=False):
 d=Path(directory);d.mkdir(parents=True,exist_ok=True)
 for name,value in [('descent-diagnostic.json',configuration()),('descent-diagnostic-procedure.json',procedure())]:
  (d/name).write_text(json.dumps(value,indent=2)+'\n')
 (d/'descent-diagnostic.bin').write_bytes(image_bytes())
def native():
 r=base_native(configuration(),expect_signal_loss=False);r['category_d_radar']=True
 a=r['vehicle']['radar']['rendezvous_acquisition']
 assert max(abs(x) for x in a['gimbal']['shaft_trunnion_deg'])>1
 assert a['transponder']['reply_available'] and a['data_good']
 assert r['vehicle']['radar']['rendezvous_aperture_body_m']==[1.,0.,0.]
 assert r['vehicle']['radar']['landing_beams']['last']['velocity_good']
 assert r['vehicle']['radar']['landing_beams']['last']['altimeter_fm']['data_good']
 assert all(b['returning_rays']==5 for b in r['vehicle']['radar']['landing_beams']['last']['beams'])
 return r
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--output',required=True,type=Path);a=p.parse_args()
 a.output.write_text(json.dumps(native(),indent=2)+'\n')
 print('PASS: mechanical antenna, two-way link and mounted radar across 50 native boundaries')

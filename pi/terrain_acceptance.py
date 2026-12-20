"""Shared terrain/contact/radar diagnostic; no historical flight claim."""
import json,argparse
from pathlib import Path
from contact_signal_acceptance import configuration as base_configuration,procedure,image_bytes,native as base_native
from lunar_environment import RADIUS

def configuration():
 c=base_configuration()
 c['terrain']=dict(vertices_m=[[-30,-30,RADIUS], [30,-30,RADIUS+.06], [30,30,RADIUS+.06], [-30,30,RADIUS]],triangles=[[0,1,2],[0,2,3]],reflectivity=[.5,.5],minimum_radar_reflectivity=.1,provenance='Synthetic 0.001 slope and scalar reflectivity; not Apollo calibration')
 return c
def write_fixtures(directory,count=128,gimbal=False,separation=False):
 d=Path(directory);d.mkdir(parents=True,exist_ok=True)
 for name,value in [('descent-diagnostic.json',configuration()),('descent-diagnostic-procedure.json',procedure())]:
  (d/name).write_text(json.dumps(value,indent=2)+'\n')
 (d/'descent-diagnostic.bin').write_bytes(image_bytes())
def native():
 r=base_native(configuration());r['terrain']=True
 assert r['vehicle']['terrain']['sha256']==r['vehicle']['radar']['terrain']['sha256']
 assert any(abs(x['vehicle']['landing_gear']['last']['force_body_n'][0])>0 for x in r['trace'])
 return r
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--output',required=True,type=Path);a=p.parse_args()
 a.output.write_text(json.dumps(native(),indent=2)+'\n')
 print('PASS: shared terrain/contact/radar across 50 native boundaries')

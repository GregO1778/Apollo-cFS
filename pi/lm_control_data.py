"""Nominal 1968 MIT Luminary control data, not Apollo 17 flight calibration.

Locations are in the LM vehicle station system, not relative to current COM.
R-567 section 6, November 1968, printed pages 6-7/8 and 6-11/12/13/14.
"""
from pathlib import Path
import hashlib
from reference_frames import vector

SOURCE_SHA256 = 'd2fcc917f76b2e94d7b09c5019cd56441d529c81b513327202c3595c5840db34'
SOURCE_URL = 'https://www.ibiblio.org/apollo/NARA-SW/R-567-sec6.pdf'
# Inertia entries are actual matrix entries, including signed products.
MASS_POINTS = {
 'descent': [
  (0.,7047.5,[5.5245,.0059,.0406],[[16225.4,-91.4,-611.2],[-91.4,16834.,-359.1],[-611.2,-359.1,20333.9]]),
  (.5,11036.4,[4.9302,.0034,.0254],[[23725.,-118.9,-783.5],[-118.9,28258.7,-364.7],[-783.5,-364.7,30017.5]]),
  (1.,15025.3,[4.7515,.0022,.0183],[[31222.2,-127.5,-835.5],[-127.5,33931.6,-369.8],[-835.5,-369.8,33968.8]])],
 'ascent': [
  (0.,2629.9,[6.5588,.0023,.1097],[[4445.3,-38.9,-85.4],[-38.9,3921.,32.2],[-85.4,32.2,2825.2]]),
  (.5,3781.6,[6.3261,.0022,.0760],[[6795.3,-39.2,-152.2],[-39.2,4414.7,32.2],[-152.2,32.2,5648.3]]),
  (1.,4933.3,[6.2036,.0026,.0582],[[9138.9,-38.2,-187.2],[-38.2,4684.6,32.3],[-187.2,32.3,8250.5]])]}
# Luminary210 INPUT_OUTPUT_CHANNEL_BIT_DESCRIPTIONS: channel 032 bits 1..8.
# Same numbered jets as WIRES below; active-low crew isolation indications.
CREW_DISABLE_PAIRS = ((2,4),(5,8),(1,3),(6,7),(14,16),(13,15),(9,12),(10,11))
CREW_DISABLE_BITS = {jet:bit for bit,pair in enumerate(CREW_DISABLE_PAIRS,1) for jet in pair}
NAVIGATION_BASE_M = [7.79780,0.,1.266825]
RCS_FUEL_KG = 266.7
# Jet numbering is GSOP 6.4.1.4. Channel assignment agrees with
# VirtualAGC Contributed/LM_Simulator/modules/AGC_Attitude.tcl update_RCS.
WIRES = [(5,1),(5,2),(6,2),(6,7),(5,3),(5,4),(6,1),(6,6),
         (5,5),(5,6),(6,4),(6,5),(5,7),(5,8),(6,3),(6,8)]


def verify_source():
 path=Path(__file__).resolve().parent/'references/Luminary-GSOP-control-data-1968.pdf'
 if hashlib.sha256(path.read_bytes()).hexdigest()!=SOURCE_SHA256:
  raise ValueError('Luminary control-data source identity mismatch')
 return SOURCE_SHA256


def mass_properties(stage, fraction):
 import math
 if stage not in MASS_POINTS or type(fraction) not in (int,float) or not math.isfinite(fraction) or not 0<=fraction<=1:
  raise ValueError('Known stage and propellant fraction in [0,1] required')
 # GSOP 6.4.3 explicitly specifies parabolic interpolation; no extrapolation.
 weights=[2*(fraction-.5)*(fraction-1),-4*fraction*(fraction-1),2*fraction*(fraction-.5)]
 points=MASS_POINTS[stage]
 def mix(values):return sum(w*v for w,v in zip(weights,values))
 return dict(mass_kg=mix([p[1] for p in points]),
  com_station_m=[mix([p[2][i] for p in points]) for i in range(3)],
  inertia_kg_m2=[[mix([p[3][i][j] for p in points]) for j in range(3)] for i in range(3)],
  rcs_depletion_included=False,source_sha256=SOURCE_SHA256,
  basis='1968 GSOP nominal mass table with full RCS load',apollo17_calibrated=False)


def rcs_configuration(com_station_m):
 com=vector(com_station_m,3,'Vehicle COM station')
 jets=[]
 for q,(y,z) in enumerate(((1,1),(1,-1),(-1,-1),(-1,1))):
  for j in range(4):
   position=([6.57352,y*1.67894,z*1.67894] if j==0 else
             [6.31698,y*1.67894,z*1.67894] if j==1 else
             [6.4516,y*1.5621,z*1.68529] if j==2 else
             [6.4516,y*1.68529,z*1.5621])
   direction=([-1,0,0] if j==0 else [1,0,0] if j==1 else [0,0,-z] if j==2 else [0,-y,0])
   channel,bit=WIRES[q*4+j]
   jets.append(dict(name=f'GSOP-jet-{q*4+j+1}',channel=channel,bit=bit,crew_disable_bit=CREW_DISABLE_BITS[q*4+j+1],
    direction_body=direction,location_body_m=[a-b for a,b in zip(position,com)],
    thrust_n=444.82,isp_s=444.82/(.1610*9.80665),time_constant_s=0.))
 return dict(fuel_kg=RCS_FUEL_KG,enabled=True,jets=jets,
  provenance='R-567 section 6 (1968), pp.6-7/8,6-21/22/23. Nominal force geometry; Luminary210 channel 032 crew-disable pair mapping with estimated hard physical isolation; this configuration excludes valve delays, firing penalty and plume impingement.')


def timed_rcs_configuration(com_station_m, descent_attached=False):
 config=rcs_configuration(com_station_m)
 if type(descent_attached) is not bool:raise ValueError('Explicit attached-stage selection required')
 if descent_attached:
  from rigid_body import cross
  # GSOP pp.6-23/24: plume wrench about FMES origin [6.4516,0,0].
  forces=[[-35.586,-28.308,-28.308],[-35.586,-28.308,28.308],[-165.474,33.341,33.341],[-35.586,28.308,-28.308]]
  torques=[[0,-111.663,111.663],[0,111.663,111.663],[0,297.612,-297.612],[0,-111.663,-111.663]]
  lever=[a-b for a,b in zip([6.4516,0,0],com_station_m)]
  for index,force,torque in zip((1,5,9,13),forces,torques):
   config['jets'][index]['secondary_force_body_n']=force
   config['jets'][index]['secondary_torque_body_nm']=[a+b for a,b in zip(torque,cross(lever,force))]
 config['timing']=dict(on_delay_s=.019,off_delay_s=.015,minimum_pulse_s=.013,
  ignition_propellant_kg=.0009525,provenance='R-567 section 6 (1968), printed pp.6-21/22')
 config['provenance']='1968 MIT GSOP nominal RCS force, position, delayed-step response and firing penalty; includes attached-stage plume impingement when selected; not Apollo 17 calibration'
 return config


def ascent_engine_configuration(control='pgns'):
 """GSOP 6.4.7 nominal delayed-step APS; no flight calibration implied."""
 verify_source()
 if control not in ('pgns','ags','selected'):raise ValueError('Known APS control authority required')
 return dict(thrust_n=15568.8,isp_s=309.,control=control,
  ignition_delay_s=.382,shutdown_delay_s=.10,
  provenance='R-567 section 6 (1968), printed pp.6-28/29: nominal APS delayed-step thrust and ISP; not Apollo 17 calibration')


def descent_engine_configuration():
 """Source nominal DPS in thrust units; voltage calibration is not inferred."""
 verify_source()
 maximum=43203.3
 return dict(max_thrust_n=maximum,isp_s=303.,fraction_per_pulse=.0035*3645/maximum,
  initial_fraction=5337.9/maximum,minimum_fraction=5337.9/maximum,
  counter_ground_at_minimum=True,response_s=.3,ignition_delay_s=2.55,
  shutdown_delay_s=.38,on_off_response='delayed-step',erosion_n_s=2.525,
  isp_curve=[[x*46706.33,y] for x,y in ((.114,289.7),(.115,292.7),(.252,293.6),(.401,295.),(.925,303.),(.945,299.))],
  provenance='R-567 section 6 (1968), pp.6-25/27: nominal thrust-domain counter gain, grounding, valve delays, throttle lag, full-throttle erosion and tabulated ISP; no ISP extrapolation; not Apollo 17 calibration')

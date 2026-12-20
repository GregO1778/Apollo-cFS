"""Run original CM P34 targeting, P40 burn and continuous coast in an isolated cFS runtime and native CPU."""
import argparse,json
from pathlib import Path
from c1_cfs_powered import CfsLmComputer
from cm_rendezvous_acceptance import run as controls
from run_lm_reference_clock_cfs_acceptance import run as isolated
from cm_rendezvous_evidence import assess

FIELDS=('plant','samples','output_frames','output_sha256','checks','transitions','measurements','loads','targeting','intercept','navigation_refresh','residual_trim','midcourse')
CPU_FIELDS=('cycles','pc','a','l','q','eb','fb','interrupt','relays','channel5','channel6','channel11','channel12','channel13','dsky','pgns_initialization')

def register_word(value):
 # Older agc_host.c producers sign-extended 16-bit registers to unsigned C
 # int. Keep strict legacy decoding for immutable historical evidence.
 if type(value) is int and (0<=value<=0xffff or 0xffff8000<=value<=0xffffffff):
  return value & 0xffff
 raise ValueError('Expected a 16-bit register or its unsigned sign extension')

def compare_runs(native,actual):
 # Presentation metadata and the transport-specific sensor envelope differ.
 # Compare required machine fields explicitly at cutoff and at final arrival.
 comparisons={k:k in native and k in actual and native[k]==actual[k] for k in FIELDS}
 if native.get('terminal_braking') is not None or actual.get('terminal_braking') is not None:
  comparisons['terminal_braking']=native.get('terminal_braking') is not None and native.get('terminal_braking')==actual.get('terminal_braking')
 for phase in ('burn_state','state'):
  left=native.get(phase,{});right=actual.get(phase,{})
  for key in CPU_FIELDS:
   valid=key in left and key in right
   if valid and key in ('pc','a','l','q','eb','fb'):
    try:valid=register_word(left[key])==register_word(right[key])
    except ValueError:valid=False
   elif valid:valid=left[key]==right[key]
   comparisons[phase+'.'+key]=valid
 return comparisons

def acceptance(lm,terminal_braking=False,target_lead_rad=.005,braking_mode="rcs"):
 native=controls(progress=lambda row:print('native',json.dumps(row),flush=True),terminal_braking=terminal_braking,target_lead_rad=target_lead_rad,braking_mode=braking_mode)
 if native.get('error') is not None:return dict(passed=False,native=native)
 actual=controls(CfsLmComputer(lm.bridge,target='CM'),progress=lambda row:print('cFS',json.dumps(row),flush=True),terminal_braking=terminal_braking,target_lead_rad=target_lead_rad,braking_mode=braking_mode)
 comparisons=compare_runs(native,actual);matched=all(comparisons.values())
 audit=assess
 if terminal_braking:
  if braking_mode=='sps':
   from cm_sps_braking_evidence import assess as audit
  else:
   from cm_terminal_braking_evidence import assess as audit
 audits=dict(native=audit(native),cfs=audit(actual))
 return dict(passed=native['passed'] and actual['passed'] and matched and all(x['passed'] for x in audits.values()),native_cfs_match=matched,comparisons=comparisons,audits=audits,native=native,cfs=actual,historical_flight_validated=False)

if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--runtime',required=True);p.add_argument('--build',required=True);p.add_argument('--output',required=True);p.add_argument('--terminal-braking',action='store_true');p.add_argument('--target-lead-rad',type=float,default=.005);p.add_argument('--braking-mode',choices=('rcs','sps'),default='rcs');a=p.parse_args()
 result=isolated(a.runtime,a.output,lambda computer:acceptance(computer,a.terminal_braking,a.target_lead_rad,a.braking_mode),'cm_rendezvous',a.build,prepare=False)
 print(json.dumps(dict(passed=result['passed'],error=result.get('error'))));raise SystemExit(0 if result['passed'] else 1)

"""Nominal Saturn thrust-OK thresholds, separate from physical release limits.

SA-507 manual p3-1: F-1 90%, J-2 65%. Equivalent pressure-to-thrust mapping
is an engineering estimate; no AS-512 transducer calibration is asserted.
"""
import copy,hashlib
from pathlib import Path

SOURCE='references/Saturn-V-SA507-flight-manual.pdf'
SHA='4ca06f415b6c9ebd2efd524d123bc1319b8a3168219572e56d139021c09268c2'

def configure(configuration):
 if hashlib.sha256((Path(__file__).resolve().parent/SOURCE).read_bytes()).hexdigest()!=SHA:raise ValueError('Saturn pressure-switch source changed')
 c=copy.deepcopy(configuration)
 for name,s in c['propulsion']['stages'].items():
  s['engine_out_fraction']=.9 if name=='SIC' else .65
  # Separate numeric guard on the remaining thrust at pyro firing; pressure
  # switch deactivation itself does not permit premature physical release.
  s['separation_thrust_fraction']=.02
 report=dict(source_file=SOURCE,sha256=SHA,pdf_page=36,printed_page='3-1',
  nominal_switch_fraction={'SIC':.9,'SII':.65,'SIVB':.65},
  estimates=['Pressure is represented by normalized thrust','Physical release guard at two percent residual thrust'],
  AS512_pressure_calibration_verified=False)
 c['provenance']+='; nominal SA-507 thrust-OK switches with separate estimated two-percent release guard'
 return c,report

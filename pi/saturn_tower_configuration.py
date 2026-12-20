"""Optional launch-escape assembly mass split and explicit crew procedure.

Table 16-3 spacecraft totals fall from 52738 to 48609 kg. Treating the entire
4129 kg difference as LET/BPC hardware is a documented engineering estimate.
No trajectory target or flight-software word is changed by this configuration.
"""
import copy,hashlib
from pathlib import Path
from rigid_body import parallel_axis,physical_inertia

def configure(vehicle,navigation):
 root=Path(__file__).resolve().parent
 source='references/AS512-flight-evaluation-NASA-TM-X-69534.pdf'
 sha='8e543894efef0d9a3862ded599001d1d9c83b0e5684f85dbe85abd981f2eaa42'
 if hashlib.sha256((root/source).read_bytes()).hexdigest()!=sha:raise ValueError('Tower mass source changed')
 c=copy.deepcopy(vehicle);nav=copy.deepcopy(navigation)
 if 'tower' in c:raise ValueError('Tower already split from payload')
 mass=52738.-48609.;total=c['propulsion']['payload_kg'];keep=total-mass;old=c['geometry']['payload']
 center=[105.,0.,0.];specific=[[.3,0,0],[0,12.,0],[0,0,12.]]
 retained_center=[(total*a-mass*b)/keep for a,b in zip(old['center_body_m'],center)]
 p=parallel_axis(mass,[a-b for a,b in zip(center,old['center_body_m'])]);q=parallel_axis(keep,[a-b for a,b in zip(retained_center,old['center_body_m'])])
 retained=[[ (total*old['inertia_per_kg_m2'][i][j]-mass*specific[i][j]-p[i][j]-q[i][j])/keep for j in range(3)] for i in range(3)]
 physical_inertia(retained)
 # Preserve the instrument's structural station when the payload label's
 # center changes. Otherwise a mass split would silently move the IU.
 nav['offset_m']=[a+b-d for a,b,d in zip(old['center_body_m'],nav['offset_m'],retained_center)]
 c['geometry']['payload']=dict(center_body_m=retained_center,inertia_per_kg_m2=retained)
 c['geometry']['TOWER']=dict(center_body_m=center,inertia_per_kg_m2=specific)
 c['tower']=dict(mass_kg=mass,release_delay_s=.05,automatic_crew_after_aft_release_s=5.,
  provenance='Derived Table16-3 spacecraft mass difference; estimated LET/BPC split, 5 s crew response after physical aft-interstage separation and 50 ms release delay. No LVDC tower output is invented.')
 c['releases']['TOWER']=dict(retained_impulse_body_ns=[-100.,0,0],application_point_body_m=[100.,0,0])
 c['provenance']+='; optional crew LET/BPC jettison; original initial payload COM/inertia preserved'
 return c,nav,dict(source_file=source,sha256=sha,pdf_page=229,printed_page='16-5',mass_kg=mass,
  estimates=['All spacecraft mass difference assigned to LET/BPC','Tower center station 105 m and specific inertia (0.3,12,12) m2',
   'Five-second simulated crew response to actual aft-interstage release','50 ms release delay and 100 N s spring impulse'],
  limitations=['Detached tower motor/drag and detailed pyro circuits are not modeled','Not a flight-measured crew response or tower mass survey'],
  initial_mass_center_and_inertia_preserved=True,trajectory_used_for_fitting=False)

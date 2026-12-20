"""Combined pitch derivatives from D-4280 Figure 16(a); not roll damping."""
import hashlib,json,math
from pathlib import Path
ROOT=Path(__file__).resolve().parent
SHA256='166f6876dbd742877b8f0808374173a8bc1a26c9ba1ed663f1d33bf56e5d8d35'

def load():
 raw=(ROOT/'references/d4280-pitch-damping-v1.json').read_bytes()
 if hashlib.sha256(raw).hexdigest()!=SHA256:raise ValueError('Damping source review identity mismatch')
 return json.loads(raw)

def derivative(*,mach,alpha_deg,allow_trace_interpolation=False):
 if any(type(x) not in (int,float) or not math.isfinite(x) for x in (mach,alpha_deg)):
  raise ValueError('Finite Mach and angle required')
 if type(allow_trace_interpolation) is not bool:raise ValueError('Explicit interpolation choice required')
 data=load();matches=[c for c in data['curves'] if c['mach']==mach]
 if len(matches)!=1:raise ValueError('No reviewed pitch derivative at this Mach')
 c=matches[0];rows=c['rows'];exact=next((r for r in rows if r['alpha_deg']==alpha_deg),None)
 if not 0<=alpha_deg<=360:raise ValueError('No unreviewed periodic extension')
 if exact:
  value=exact['value'];source_class=exact['source_class'];bracket=[alpha_deg,alpha_deg]
 else:
  if not allow_trace_interpolation:raise ValueError('Explicit engineering interpolation required')
  left,right=next((a,b) for a,b in zip(rows,rows[1:]) if a['alpha_deg']<alpha_deg<b['alpha_deg'])
  f=(alpha_deg-left['alpha_deg'])/(right['alpha_deg']-left['alpha_deg'])
  value=left['value']+f*(right['value']-left['value']);bracket=[left['alpha_deg'],right['alpha_deg']]
  source_class='engineering_interpolation_of_'+('test_derived_curve' if left['source_class']==right['source_class']=='test_derived_curve' else 'mixed_source_curve')
 return dict(combined_pitch_derivative_per_rad=value,source_class=source_class,bracket_deg=bracket,
  negative_damping=value>0,plot_read_bound_per_rad=c['read_error_pixels']/c['pixels_per_coefficient'],
  measurement_uncertainty=None,separate_rate_derivatives_available=False,roll_derivative_available=False,
  reference_cg_x_over_d=data['reference_cg_x_over_d'],reference_cg_z_over_d=data['reference_cg_z_over_d'],
  full_scale_transfer_qualified=False)

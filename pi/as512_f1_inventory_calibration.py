"""Component-only S-IC inventory fit; trajectory remains a held-out check.

An equivalent pre-ignition LOX draw reconciles Table 5-3 startup inventories.
Its zero net force, constant draw, mean flow and common ignition delay are
engineering estimates, not a reconstructed set of F-1 valve measurements.
"""
import argparse,copy,hashlib,json,math
from pathlib import Path

ROOT=Path(__file__).resolve().parent
SOURCE='references/AS512-flight-evaluation-NASA-TM-X-69534.pdf'
SHA='8e543894efef0d9a3862ded599001d1d9c83b0e5684f85dbe85abd981f2eaa42'
POUND=.45359237
# Table 5-3, printed p5-8 / PDF p73, visually checked.
INVENTORY_LBM={'ignition':[1431921.,3314388.], 'release':[1409906.,3239298.],
               'center_cutoff':[182160.,398064.], 'outboard_cutoff':[26305.,36479.]}

def calibrate(configuration):
    if hashlib.sha256((ROOT/SOURCE).read_bytes()).hexdigest()!=SHA:raise ValueError('S-IC calibration source changed')
    c=copy.deepcopy(configuration);s=c['propulsion']['stages']['SIC']
    if 'ground_preflow' in s:raise ValueError('S-IC preflow already configured')
    inventories={k:[x*POUND for x in v] for k,v in INVENTORY_LBM.items()}
    start=inventories['ignition'];release=inventories['release'];center=inventories['center_cutoff']
    fuel_rate=(release[0]-center[0])/139.30
    oxygen_rate=(release[1]-center[1])/139.30
    ratio=oxygen_rate/fuel_rate;flow=fuel_rate+oxygen_rate
    fuel_start=start[0]-release[0];ox_start=start[1]-release[1]
    rise=s['rise_s'];hold=c['pad']['release_seconds']-c['pad']['ignition_seconds']
    # Solve integral of the first-order thrust/flow rise over pad hold.
    lo,hi=0.,hold
    for _ in range(60):
        t=(lo+hi)/2;area=t-rise*(-math.expm1(-t/rise))
        if area*fuel_rate<fuel_start:lo=t
        else:hi=t
    delay=hold-(lo+hi)/2
    if delay<=0:raise ValueError('Pad hold cannot reproduce source startup consumption')
    preflow=ox_start-fuel_start*ratio
    if preflow<0:raise ValueError('Startup fit would require negative LOX preflow')
    s.update(ignition_delay_s=delay,ground_preflow=dict(fuel_kg=0.,oxidizer_kg=preflow,
        provenance='Equivalent constant symmetric pre-ignition LOX expulsion fitted to Table 5-3; estimated mechanism and zero net thrust, not measured valve flow'))
    # Keep individual-engine flow differences from the standard-condition
    # table, with a common scale to the independently published inventory draw.
    scale=flow/sum(e['engine_flow_kg_s'] for e in s['engines'])
    for e in s['engines']:e['engine_flow_kg_s']*=scale;e['mixture_ratio']=ratio
    s['engine_flow_kg_s']=s['engines'][0]['engine_flow_kg_s'];s['mixture_ratio']=ratio
    center_index=s['center_engine_index']
    vac=lambda e:e['engine_thrust_n']+e['nozzle']['exit_area_m2']*e['nozzle']['reference_pressure_pa']
    # Published shutdown impulses p5-7: center 669632, outboards 2593423 lbf s.
    for i,e in enumerate(s['engines']):
        e['fall_s']=(669632.*4.4482216152605/vac(e) if i==center_index else
                     2593423.*4.4482216152605/sum(vac(x) for j,x in enumerate(s['engines']) if j!=center_index))
    s['fall_s']=s['engines'][0]['fall_s']
    s['level_cutoff']=dict(fuel_kg=inventories['outboard_cutoff'][0],oxidizer_kg=inventories['outboard_cutoff'][1],delay_s=.02,
        provenance='Equivalent inventory thresholds from Table 5-3 OECO; estimated 20 ms circuit delay. Actual enable remains original selector controlled.')
    c['provenance']+='; S-IC component inventory/startup/cutoff fit; independent trajectory NOT fitted'
    report=dict(source_file=SOURCE,source_sha256=SHA,pdf_pages=[72,73],printed_pages=['5-7','5-8'],
        inventories_lbm=INVENTORY_LBM,mean_main_flow_kg_s=flow,mean_mixture_ratio=ratio,
        delay_s=delay,equivalent_preflow_oxidizer_kg=preflow,
        estimates=['Common ignition delay and 0.35 s chamber rise','Constant main-flow fit, no flight pressure/temperature curve',
                   'Common main-flow mixture ratio; preserves standard-condition relative engine flows',
                   'Startup excess LOX is symmetric zero-thrust expulsion','Fixed exponential tail from reported shutdown impulse',
                   'Equivalent inventory level thresholds and 20 ms circuit delay'],
        trajectory_used_for_fitting=False,independent_trajectory_validated=False)
    return c,report

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--input',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    c,r=calibrate(json.loads(a.input.read_text()));a.output.mkdir(exist_ok=False)
    (a.output/'vehicle_config.json').write_text(json.dumps(c,indent=2)+'\n')
    (a.output/'calibration.json').write_text(json.dumps(r,indent=2)+'\n')

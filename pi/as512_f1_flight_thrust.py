"""Independent propulsion-chart estimate, without fitting trajectory vectors.

Figure 5-3 differs from Table 5-2's standardized engine conditions. Two coarse
chart readings constrain a fixed site-thrust/ambient-pressure approximation.
This deliberately does not reproduce every time-varying chamber condition.
"""
import copy
import hashlib
from pathlib import Path

SOURCE='references/AS512-flight-evaluation-NASA-TM-X-69534.pdf'
SHA='8e543894efef0d9a3862ded599001d1d9c83b0e5684f85dbe85abd981f2eaa42'


def configure(configuration):
    if hashlib.sha256((Path(__file__).parent/SOURCE).read_bytes()).hexdigest()!=SHA:
        raise ValueError('Flight-thrust source changed')
    c=copy.deepcopy(configuration);s=c['propulsion']['stages']['SIC']
    # Visually digitized Fig5-3 / PDF70, not a six-component trajectory table.
    sea=34.5e6; vacuum=40.2e6; uncertainty=.2e6
    engines=s['engines'];scale=sea/sum(e['engine_thrust_n'] for e in engines)
    area=(vacuum-sea)/(len(engines)*101325.)
    for e in engines:
        e['engine_thrust_n']*=scale
        e['nozzle']=dict(exit_area_m2=area,reference_pressure_pa=101325.)
    center=s['center_engine_index']
    vac=lambda e:e['engine_thrust_n']+area*101325.
    outboard_vac=sum(vac(e) for i,e in enumerate(engines) if i!=center)
    for i,e in enumerate(engines):
        # Section5.4 / PDF72 p5-7: 669,632 and 2,593,423 lbf s.
        e['fall_s']=(669632.*4.4482216152605/vac(e) if i==center else 2593423.*4.4482216152605/outboard_vac)
    s['engine_thrust_n']=engines[0]['engine_thrust_n'];s['fall_s']=engines[0]['fall_s']
    c['provenance']+='; estimated fixed F-1 flight thrust from independent Fig5-3 endpoints, not trajectory fitting'
    return c,dict(source_file=SOURCE,source_sha256=SHA,pdf_pages=[70,72],
                  sea_stage_thrust_n=sea,vacuum_stage_thrust_n=vacuum,
                  chart_reading_uncertainty_n=uncertainty,equivalent_exit_area_m2=area,
                  assumptions=['Sea-level/site thrust represented by one constant',
                               'Near-CECO high-altitude thrust treated as vacuum endpoint',
                               'Original relative engine thrust ratios retained',
                               'Intermediate pressure response linear in modeled ambient pressure',
                               'Chart resolution uncertainty is an estimate, not a measured error distribution'],
                  reference_trajectory_used=False,historical_trajectory_validated=False)

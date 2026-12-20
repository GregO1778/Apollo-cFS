"""R5.1 source-only freeze. Never imports plant outputs or telemetry."""
import hashlib
import json
import math
from pathlib import Path
from mission_reference_corpus import load, independent_ids
from mission_reference_qualification import entry_source_review
from as512_trajectory_uncertainty import load as uncertainty

APP = Path(__file__).resolve().parent
ROOT = APP.parents[1]
PACKAGE = APP/'references/r51-v1.json'


def digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def build():
    identities = {}

    def bind(p, expected=None):
        key = p.relative_to(ROOT).as_posix()
        if key not in identities:
            identities[key] = digest(p)
        if expected and expected != identities[key]:
            raise ValueError('Source identity changed '+key)

    def catalog(n):
        p = APP/'references'/(n+'.json')
        bind(p)
        return json.loads(p.read_bytes())

    events, states = load('event'), load('state')
    for kind, source in [('event',events),('state',states)]:
        catalog('apollo17-'+kind+'-corpus-v1')
        bind(APP/source['source']['file'],source['source']['sha256'])
    blocked = entry_source_review()['affected_corpus_ids']
    catalog('apollo17-entry-source-review')
    prior = {x['seconds'] for x in catalog('apollo17-checkpoints')['events']}
    vec = catalog('as512-vector-holdouts')
    bind(APP/vec['source_file'],vec['source_sha256'])
    limits = uncertainty()['records']
    catalog('as512-trajectory-uncertainties')
    initial = catalog('as512-mission-reference')
    if initial['range_time_zero_utc'] != events['clock']['range_zero_utc']:
        raise ValueError('Range time conflict')
    hold, inputs, excluded = {}, {}, {}
    inputs['launch-geometry'] = initial
    for r in vec['records']:
        t = r['range_seconds']
        key = 'iu/'+str(t)
        match = [x for x in limits if x['start_s']<=t<=x['end_s']]
        if len(match)!=1:
            excluded[key]='No published reconstruction envelope at epoch'
            continue
        u = match[0]
        r = dict(r,frame=vec['frame'],point=vec['reference_point'],interval=u['name'])
        for field,unit,model in [('position','m',1000),('velocity','m_s',5)]:
            suffix = field+'_component_'+unit
            source = math.sqrt(3)*u[suffix]
            rounding = math.sqrt(3)*vec['rounding'][suffix]
            r[field+'_budget'] = dict(source_norm=source,rounding_norm=rounding,
                                      model_norm=model,limit_norm=source+rounding+model)
        hold[key]=r
    # Commanded times, prior checkpoint epochs and their aliases cannot score.
    output_events = {'sivb_lunar_impact','lm_impact','blackout_start','blackout_end',
                     'forward_heatshield_jettison','drogue_deployment','main_deployment','splashdown'}
    for r in events['events']:
        key='event/'+r['id']
        if r['classification']!='comparison_reference' or r['id'] in blocked:
            excluded[key]='Context or unresolved entry provenance'
        elif r['id'] in output_events:
            rounding=float(r['printed_resolution_s'])/2
            hold[key]=dict(r,rounding_s=rounding,estimated_source_s=1,
                           model_s=10,limit_s=11+rounding)
        else:
            inputs[key]=r
    used={float(r['range_seconds']) for r in inputs.values() if 'range_seconds' in r}
    for r in states['states']:
        key='state/'+r['id']
        if r['id'] in blocked:
            excluded[key]='Entry prediction provenance unresolved'
        elif float(r['range_seconds']) in prior|used or not r['id'].endswith('_cutoff'):
            excluded[key]='Command, prior checkpoint or non-cutoff epoch'
        else:
            # Compare at the simulated event, in the reported body inertial frame.
            digits=len(r['original']['speed_ft_s'].partition('.')[2])
            rounding=.1524*10**(-digits)
            hold[key]=dict(id=r['id'],range_seconds=r['range_seconds'],body=r['reference_body'],
                frame=r['velocity_reference'],speed_m_s=r['si']['speed_m_s'],
                measurement_uncertainty=r['measurement_uncertainty'],rounding_m_s=rounding,
                estimated_source_m_s=5,model_m_s=5,limit_m_s=10+rounding,
                limit_time_s=11.5)
    static=catalog('d4280-rolled-static-v1')
    dynamic=catalog('d4280-pitch-damping-v1')
    for c in static['curves']+[dynamic]:
        bind(ROOT/c['source_image'],c['source_sha256'])
    for c in static['curves']:
        c['reading_plus_instrument']=c['source_measurement_bound']+c['ordinate_read_bound_pixels']/c['pixels_per_coefficient']
    inputs['abort/static']=static
    inputs['abort/damping']=dynamic
    return dict(version=1,clock=events['clock'],sources=identities,inputs=inputs,
                required=hold,excluded=excluded,policy=POLICY,historical_agreement_passed=None)


POLICY = [
    'SI. IU position and inertial velocity residuals use separate Euclidean norms at exact printed range epochs in PACSS13. No time sliding.',
    'Common IU point. Orthogonal rotation preserves the PACSS10 error norm. Add worst-case printed rounding and independent simulation allowances linearly.',
    'Engineering targets for reconstruction comparisons are 1 km position and 5 m/s velocity, approximately 0.02 percent of Earth radius and 0.07 percent of orbital speed.',
    'Scalar cutoff speed only at corresponding modeled event. Missing speed accuracy receives an engineering allowance equal to the 5 m/s model target. No altitude or heading comparison.',
    'Event source allowance is one whole second beyond printed rounding. Ten seconds is the engineering event timing target. These estimates are screening requirements, not measured accuracy or covariance.',
    'Inputs only for abort. D-4280 tunnel conditions and trace bounds apply at sampled coordinates only. Dynamic uncertainty unknown. No Apollo 17 abort observation.',
    'Exclude unqualified PDS and APE vectors, unresolved entry and unsampled intervals. No interpolation across gaps. R5.2 must report coverage and all required residuals.',
    'Disclose all initialization, scheduling and calibration references using canonical IDs including equivalent copies. Reject holdout reuse.'
]


def verify(package, used):
    if digest(PACKAGE) != '3041c71ed52ea325c5134a212677cf0783c4aad6c5215beb88c5edf3f9178499':
        raise ValueError('Frozen package identity changed')
    expected=build()
    if json.dumps(package,sort_keys=True,allow_nan=False)!=json.dumps(expected,sort_keys=True,allow_nan=False):
        raise ValueError('Reference package differs from reviewed sources or policy')
    independent_ids(list(package['required']),used)
    if set(used)-package['inputs'].keys():
        raise ValueError('Undeclared input')
    return True

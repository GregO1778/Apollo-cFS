"""Original V47/FP8 transfer comparison; synthetic navigation inputs."""
import json
from pathlib import Path
from v47_navigation import procedure,run_native,assess_transfer
from cfs_procedure import run

def execute(native=False):
    p=procedure()
    report=run_native(p) if native else run(p,navigation=True)
    report['transfer_assessment']=assess_transfer(report)
    report['passed']=report['passed'] and report['transfer_assessment']['passed']
    report['full_navigation_initialization_validated']=False
    report['format_assessment']=assess_format(report)
    report['passed'] &= report['format_assessment']['passed']
    from v47_orbit_reference import assess
    report['orbit_assessment']=assess(report)
    report['passed'] &= report['orbit_assessment']['passed']
    return report

def compare(native,cfs):
    if not native.get('passed') or not cfs.get('passed'):
        raise ValueError('Both transfer runs must pass')
    if native.get('procedure_sha256')!=cfs.get('procedure_sha256'):
        raise ValueError('Procedure differs')
    from v47_orbit_reference import assess
    for report in (native,cfs):
        if not assess_transfer(report)['passed'] or not assess_format(report)['passed'] or not assess(report)['passed']:
            raise ValueError('Transfer or format evidence failed')
    left=native['receiver_history'];right=cfs['receiver_history']
    if not left or len(left)!=len(right):raise ValueError('Receiver history length differs')
    for n,(a,b) in enumerate(zip(left,right)):
        if a!=b:raise ValueError('Receiver/source checkpoint differs: '+str(n))
    if native['navigation']!=cfs['navigation']:raise ValueError('Link counts differ')
    for name in ('LM','AGS'):
        a=native['final_computers'][name]['state']
        b=cfs['final_computers'][name]['state']
        key='pgns_initialization' if name=='LM' else 'navigation_initialization'
        if a[key]!=b[key]:raise ValueError('Final navigation differs: '+name)
    return dict(passed=True,receiver_checkpoints=len(left),words=16,
                scope='Exact native/cFS original-program transfer comparison; not historical trajectory validation')

def signed18(word):
    if type(word) is not int or not 0<=word<2**18:raise ValueError('Expected an 18-bit word')
    return word if word<2**17 else word-2**18

def format_expected(words):
    """FP8 DLDC/CSMPV: buffer rearrangement and split-epoch arithmetic.

    Position B23, velocity B13, epoch B18/B1; retain exact raw words.
    This is a storage-format oracle, not an orbital propagation oracle.
    """
    if len(words)!=16:raise ValueError('Expected sixteen received words')
    for word in words:signed18(word)
    high=(signed18(words[3])+(signed18(words[7])>>14))&0o777777
    low=((words[7]<<3)&0o377777)|(words[7]&0o400000)
    return dict(csm_position=words[8:11],csm_velocity=words[12:15],
                epoch_high=high,epoch_low=low,
                position_ft=[signed18(w)*64 for w in words[8:11]],
                velocity_ft_s=[signed18(w)/16 for w in words[12:15]],
                epoch_seconds=signed18(high)*2+(low&0o377777)/65536)

def assess_format(report):
    try:
        a=report['transfer_assessment']
        if not a['passed']:raise ValueError('Transfer did not pass')
        expected=format_expected(a['received'])
        raw=report['final_computers']['AGS']['state']['navigation_initialization']['epoch_words']
        if len(raw)!=16:raise ValueError('Missing epoch diagnostics')
        checks=dict(csm_position=raw[:3]==expected['csm_position'],
                    csm_velocity=raw[6:9]==expected['csm_velocity'],
                    csm_epoch=raw[12]==expected['epoch_high'] and raw[14]==expected['epoch_low'],
                    lm_epoch=raw[13]==expected['epoch_high'] and raw[15]==expected['epoch_low'])
        return dict(passed=all(checks.values()),checks=checks,expected=expected,
                    scope='FP8 DLDC/CSMPV stored CSM state and shared epoch; propagation and rotation checked separately')
    except (KeyError,TypeError,ValueError) as exc:return dict(passed=False,error=str(exc))

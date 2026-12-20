"""Native crew switch diagnostic. FP8 cold start at plant attachment, no nav credit."""
import json
import sys
from pathlib import Path
from original_runtime import Computer
from lm_powered_acceptance import run_ascent, assess_ascent


def transfer(c,model,coupling,advance,context):
    fp8 = coupling.backup
    initial = c.status()['channel30']
    if initial & 0o1000 or model.engine or not model.separated:
        raise ValueError('Expected PGNS coast after structural separation')
    records = []
    for ags in (True,False):
        # Keep APS disarmed during the unqualified cold-start diagnostic.
        contact = (initial | 4) | (0o1000 if ags else 0)
        # Wait out in-flight pulses before switching, including any PGNS
        # command that would otherwise be joined midway through a pulse.
        for _ in range(500):
            state=c.status()
            jets=model.rcs
            mature=all(not on or jets.seconds-start>=jets.timing['minimum_pulse_s']
                       for on,start in zip(jets.electrical,jets.on_since))
            if mature and not ((state['channel5']|state['channel6'])&255):
                break
            coupling.advance(.02)
        else:
            raise ValueError('No safe transfer window')
        print('Transfer',ags,model.elapsed,flush=True)
        c.lib.cpu_input(0o30,contact)
        for i in range(100):
            coupling.advance(.02)
            lm = c.status()
            backup = fp8.status()
            if lm['channel30'] != contact or model.engine or model.ascent_engine.force:
                raise ValueError('Coast interlock failed')
            records.append(dict(seconds=model.elapsed,lm=lm['cycles'],ags=backup['cycles'],
                authority=model.ascent_engine.authority,channel30=lm['channel30'],
                words=model.ags_atca.snapshot()['jet_words'],rate=model.rate[:],
                ags_outputs=backup['output_writes']))
            if records[-1]['authority'] != ('ags' if ags else 'pgns'):
                raise ValueError('Authority mismatch')
    return dict(records=records,fp8=fp8.status(),navigation_qualified=False)


def main(path):
    if path.exists():raise FileExistsError(path)
    result=run_ascent(.02,lambda *args:print(str(args)[:120],flush=True),continuous_epoch=True,
                      landed_stack=True,backup=Computer('FP8'),continuation=transfer)
    result['assessment']=assess_ascent(result)
    path.write_text(json.dumps(result,allow_nan=False))
    print(result['assessment'])


if __name__=='__main__':
    main(Path(sys.argv[1]))

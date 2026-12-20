"""Check visually transcribed Apollo 17 navigation-load values against source hashes.

Only the listed subset is covered. No clock, alignment flag or mission state is
inferred from this subset. Original P27 transport acceptance is opt-in.
"""
import argparse
import hashlib
import json
from pathlib import Path
from agc_state_units import decode

ROOT=Path(__file__).resolve().parent


def verify():
    data=json.loads((ROOT/'references/apollo17-navigation-subset.json').read_text())
    result=dict(passed=True,loads={},full_navigation_initialization_validated=False,
                unresolved=data['unresolved'])
    for computer,entry in data['sources'].items():
        actual=hashlib.sha256((ROOT/'references'/entry['file']).read_bytes()).hexdigest()
        if actual!=entry['sha256']:raise ValueError('Archived source hash mismatch: '+computer)
        tephem=[int(w,8) for w in entry['tephem_words_octal']]
        if any(not 0<=w<0o40000 for w in tephem) or len(tephem)!=3:
            raise ValueError('Expected canonical positive triple-precision TEPHEM')
        centiseconds=(tephem[0]<<28)+(tephem[1]<<14)+tephem[2]
        if centiseconds!=entry['tephem_printed_centiseconds']:raise ValueError('TEPHEM transcription mismatch')
        load=dict(program=entry['program'],source_sha256=actual,tephem_words=tephem,
                  tephem_address=int(entry['tephem_address_octal'],8),tephem_centiseconds=centiseconds)
        if 'matrix_words_octal' in entry:
            words=[int(w,8) for w in entry['matrix_words_octal']]
            values=[decode(words[i:i+2],2) for i in range(0,18,2)]
            # The printed decimals are rounded; allow half a DP quantum plus
            # their printed final-place uncertainty, not an arbitrary fit.
            for value,printed in zip(values,entry['matrix_printed_values']):
                if abs(value-printed)>1/(1<<28)+5e-10:
                    raise ValueError('Matrix octal/engineering transcription mismatch')
            rows=[values[i:i+3] for i in range(0,9,3)]
            residual=max(abs(sum(rows[i][k]*rows[j][k] for k in range(3))-(i==j))
                         for i in range(3) for j in range(3))
            if residual>3e-8:raise ValueError('Transcribed matrix fails quantized orthogonality check')
            load.update(matrix_words=words,matrix_address=int(entry['matrix_address_octal'],8),
                        matrix_rows=rows,orthogonality_residual=residual)
        result['loads'][computer]=load
    from apollo17_navigation_parameters import verify as verify_parameters
    result['navigation_parameters']=verify_parameters()
    return result


def native_acceptance():
    from agc_p27 import apply_block
    from original_runtime import OriginalSession
    report=verify();report['transport']={}
    for computer,load in report['loads'].items():
        session=OriginalSession()
        try:
            session.command({'command':'load','program':load['program']})
            session.command({'command':'step','seconds':2})
            for key in ('RSET','VERB','3','7','ENTER','0','0','ENTER'):
                session.command({'command':'key','key':key})
            results=[apply_block(session,load['tephem_address'],load['tephem_words'])]
            if 'matrix_words' in load:
                results.append(apply_block(session,load['matrix_address'],load['matrix_words']))
            for block in report['navigation_parameters']['computers'][computer]['blocks']:
                if block['loadable']:
                    results.append(apply_block(session,block['address'],block['words']))
            # Check all earlier blocks again after the final update.
            for result in results:
                address=int(result['address_octal'],8)
                result['final_readback']=[session.command({'command':'memory','bank':a//0o400,'address':a%0o400})['value']
                    for a in range(address,address+len(result['expected']))]
                result['passed'] &= result['final_readback']==result['expected']
            flag=session.command({'command':'state'})['pgns_initialization']['reference_matrix_valid']
            if flag:raise ValueError('Unexpected alignment flag after storage loading')
            report['transport'][computer]=dict(passed=all(r['passed'] for r in results),
                results=results,image_identity=session.identity(),reference_matrix_valid=flag)
        finally:session.close()
    report['passed']=all(r['passed'] for r in report['transport'].values())
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--native',action='store_true')
    p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    result=native_acceptance() if a.native else verify()
    a.output.write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
    print('Source subset verified; complete navigation initialization remains unvalidated')

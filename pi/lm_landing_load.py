"""Source-checked landing guidance subset; full mission loads remain separate."""
from decimal import Decimal
from fractions import Fraction
import hashlib,json
from pathlib import Path
ROOT=Path(__file__).resolve().parent
CATALOG_SHA256='66da37e2f67f86df0cd801d152bddc7c1f685860f2576bc4e9ccebba89b8c578'


def verify():
    raw=(ROOT/'references/apollo17-lm-landing-load.json').read_bytes()
    if hashlib.sha256(raw).hexdigest()!=CATALOG_SHA256:raise ValueError('Landing-load catalog changed without source review')
    data=json.loads(raw)
    if hashlib.sha256((ROOT/'references'/data['source_file']).read_bytes()).hexdigest()!=data['source_sha256']:
        raise ValueError('Landing-load PDF identity mismatch')
    results=[]
    for row in data['records']:
        words=[int(w,8) for w in row['words_octal']]
        negative=bool(words[0]&0o40000)
        if any(bool(w&0o40000)!=negative for w in words):raise ValueError('Noncanonical load words')
        magnitude=[w^0o77777 for w in words] if negative else words
        raw_value=magnitude[0] if len(words)==1 else magnitude[0]*16384+magnitude[1]
        quantum=Fraction(2)**(row['scale_exponent']-14*len(words))
        actual=raw_value*quantum*(-1 if negative else 1)
        printed=Decimal(row['printed_agc_value'])
        error=abs(actual-Fraction(printed))
        tolerance=quantum/2+Fraction(Decimal(10)**printed.as_tuple().exponent)/2
        compatible=error<=tolerance
        if compatible != (row['status']=='verified'):raise ValueError('Source conflict classification differs: '+row['name'])
        selected=words;resolved=False
        if 'resolution' in row:
            resolution=row['resolution']
            if hashlib.sha256((ROOT/'references'/resolution['source_file']).read_bytes()).hexdigest()!=resolution['source_sha256']:
                raise ValueError('Corroborating load source identity mismatch')
            selected=[int(w,8) for w in resolution['words_octal']]
            from agc_state_units import decode_arithmetic
            corrected=Fraction(str(decode_arithmetic(selected,2**row['scale_exponent'])))
            if abs(corrected-Fraction(printed))>tolerance:
                raise ValueError('Corroborating words do not resolve decimal disagreement')
            resolved=True
        results.append(dict(**row,address=int(row['address_octal'],8),words=words,selected_words=selected,resolved=resolved,
                            decoded=float(actual),error=float(error),tolerance=float(tolerance),compatible=compatible))
    return dict(source_sha256=data['source_sha256'],records=results,
                blocked_records=[r['name'] for r in results if not r['compatible'] and not r['resolved']],
                complete_mission_load=False)


def blocks(published_octal_diagnostic=False):
    if type(published_octal_diagnostic) is not bool:raise ValueError('Explicit boolean diagnostic selection required')
    report=verify()
    if report['blocked_records'] and not published_octal_diagnostic:
        raise ValueError('Unresolved source octal/decimal disagreement: '+', '.join(report['blocked_records']))
    # Preserve every printed word in a deliberately labeled diagnostic. This
    # option does not certify the conflicting value as a calibrated constant.
    return [dict(address=r['address'],words=r['words'] if published_octal_diagnostic else r['selected_words'],name=r['name']) for r in report['records']]

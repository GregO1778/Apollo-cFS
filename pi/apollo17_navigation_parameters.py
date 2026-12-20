"""Published navigation subset loaded through original P27; not flight initialization."""
import argparse
from decimal import Decimal
from fractions import Fraction
import hashlib
import json
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parent
# A catalog edit cannot redirect loading into flags or another image's variables.
LAYOUT = {
    'LM': ('Luminary210', {'X789': (0o1700, 6, 3), '-AYO,AXO': (0o1711, 4, 0),
                           '504LM': (0o2012, 6, 0), 'RLS': (0o2020, 6, 27)}),
    'CM': ('Artemis072', {'UNITW': (0o1711, 6, 0), '504LM': (0o2011, 6, 0),
                         'RLS': (0o2025, 6, 27)}),
}


def assess_pair(words, exponent, printed):
    """Rational decoding; allowance is half a quantum plus printed rounding."""
    if len(words) != 2 or any(type(w) is not int or not 0 <= w <= 0o77777 for w in words):
        raise ValueError('Two 15-bit words required')
    negative = bool(words[0] & 0o40000)
    if bool(words[1] & 0o40000) != negative:
        raise ValueError('Canonical external double precision required')
    magnitude = [w ^ 0o77777 for w in words] if negative else words
    quantum = Fraction(2) ** (exponent - 28)
    value = ((magnitude[0] << 14) + magnitude[1]) * quantum * (-1 if negative else 1)
    decimal = Decimal(printed)
    if not decimal.is_finite():
        raise ValueError('Finite published decimal required')
    rounding = Fraction(Decimal(10) ** decimal.as_tuple().exponent) / 2 if decimal else Fraction(0)
    error = abs(value - Fraction(decimal))
    tolerance = quantum / 2 + rounding
    return dict(decoded=float(value), printed=printed, error=float(error),
                tolerance=float(tolerance), quantum=float(quantum), passed=error <= tolerance)


def verify(data=None):
    if data is None:
        data = json.loads((ROOT/'references/apollo17-navigation-parameters.json').read_text(encoding='utf-8'))
    if data.get('schema_version') != 1 or set(data.get('computers', {})) != set(LAYOUT):
        raise ValueError('Expected schema 1 with LM and CM')
    report = dict(passed=True, computers={}, full_navigation_initialization_validated=False,
                  complete_flight_load=False)
    catalog = {e['file']: e['sha256'] for e in json.loads(
        (ROOT/'references/apollo17-source-catalog.json').read_text(encoding='utf-8'))}
    for computer, (program, layout) in LAYOUT.items():
        entry = data['computers'][computer]
        expected_file = 'Apollo17-' + computer + '-final-eload.pdf'
        if entry['program'] != program or entry['file'] != expected_file:
            raise ValueError('Pinned image/source mismatch')
        digest = hashlib.sha256((ROOT/'references'/expected_file).read_bytes()).hexdigest()
        if entry['sha256'] != catalog[expected_file] or digest != entry['sha256']:
            raise ValueError('Archived source hash mismatch')
        blocks = entry['blocks']
        if len(blocks) != len(layout) or {b['name'] for b in blocks} != set(layout):
            raise ValueError('Missing, duplicate or unexpected navigation block')
        results = []
        for block in blocks:
            address, count, exponent = layout[block['name']]
            if (block['address_octal'] != format(address, '04o') or
                    type(block['scale_exponent']) is not int or block['scale_exponent'] != exponent or
                    len(block['words_octal']) != count or len(block['printed_values']) != count // 2):
                raise ValueError('Pinned block layout mismatch')
            if any(not isinstance(w, str) or re.fullmatch('[0-7]{5}', w) is None for w in block['words_octal']):
                raise ValueError('Five-digit octal source words required')
            if not block['pdf_pages'] or any(type(p) is not int or p < 1 for p in block['pdf_pages']):
                raise ValueError('Source page provenance required')
            words = [int(w, 8) for w in block['words_octal']]
            comparisons = [assess_pair(words[i:i+2], exponent, block['printed_values'][i//2])
                           for i in range(0, count, 2)]
            compatible = all(c['passed'] for c in comparisons)
            status = block['status']
            if status == 'verified' and not compatible:
                raise ValueError('Octal/decimal source conflict: ' + computer + ' ' + block['name'])
            if status not in ('verified', 'blocked_source_conflict'):
                raise ValueError('Unknown verification status')
            if status == 'blocked_source_conflict' and (compatible or not block.get('reason')):
                raise ValueError('Blocked record requires a demonstrated conflict and reason')
            results.append(dict(name=block['name'], address=address, words=words,
                                comparisons=comparisons, loadable=status == 'verified',
                                source_pages=block['pdf_pages'], status=status, reason=block.get('reason')))
        report['computers'][computer] = dict(program=program, source_sha256=digest, blocks=results)
    report['blocked_blocks'] = [computer + ':' + b['name']
        for computer, c in report['computers'].items() for b in c['blocks'] if not b['loadable']]
    return report


def native_acceptance():
    from agc_p27 import apply_block
    from original_runtime import OriginalSession
    report = verify()
    report['transport'] = {}
    for computer, entry in report['computers'].items():
        session = OriginalSession()
        try:
            session.command({'command': 'load', 'program': entry['program']})
            session.command({'command': 'step', 'seconds': 2})
            for key in ('RSET', 'VERB', '3', '7', 'ENTER', '0', '0', 'ENTER'):
                session.command({'command': 'key', 'key': key})
            def read(block):
                return [session.command({'command': 'memory', 'bank': a // 0o400,
                                         'address': a % 0o400})['value']
                        for a in range(block['address'], block['address'] + len(block['words']))]
            blocked = [(b, read(b)) for b in entry['blocks'] if not b['loadable']]
            results = [dict(name=b['name'], **apply_block(session, b['address'], b['words']))
                       for b in entry['blocks'] if b['loadable']]
            stable = all(read(b) == b['words'] for b in entry['blocks'] if b['loadable'])
            excluded = all(read(b) == before for b, before in blocked)
            flag = session.command({'command': 'state'})['pgns_initialization']['reference_matrix_valid']
            passed = stable and excluded and flag == 0 and all(r['passed'] for r in results)
            report['transport'][computer] = dict(passed=passed, results=results,
                all_blocks_retained=stable, blocked_blocks_unchanged=excluded,
                reference_matrix_valid=flag, image_identity=session.identity())
            report['passed'] &= passed
        finally:
            session.close()
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--native', action='store_true')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = native_acceptance() if args.native else verify()
    args.output.write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
    print('PASS' if result['passed'] else 'FAIL')
    raise SystemExit(0 if result['passed'] else 1)

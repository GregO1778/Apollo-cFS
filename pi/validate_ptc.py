"""Assemble archived VirtualAGC PTC diagnostics and check their octal reference.

GPL-2.0-or-later. Assembly validation is not PTC execution or flight validation.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parent


def check_listing(text):
    counts = {}
    for field in ('Implementation errors', 'Errors', 'Mismatches'):
        matches = re.findall(r'^\s*' + re.escape(field) + r':\s*(\d+)\b', text, re.MULTILINE)
        if len(matches) != 1: raise ValueError('Missing or ambiguous assembler summary: ' + field)
        counts[field] = int(matches[0])
        if counts[field]: raise ValueError('PTC assembly failed: ' + field + '=' + matches[0])
    return counts


def validate(output):
    source = ROOT / 'original/programs/PTC'
    catalog = json.loads((ROOT / 'references/vm-source-catalog.json').read_text())
    for name, expected in catalog['ptc_files'].items():
        if hashlib.sha256((source/name).read_bytes()).hexdigest() != expected:
            raise ValueError('PTC source hash mismatch: ' + name)
    assembler = ROOT / 'original/vendor/yaASM.py/yaASM.py'
    report = {'passed': False, 'ptc_self_test_passed': False, 'full_mission_validated': False,
              'upstream_commit': catalog['repositories']['virtualagc']['commit'],
              'source_sha256': catalog['ptc_files'], 'mode': 'archived PTC assembly comparison'}
    with tempfile.TemporaryDirectory(prefix='apollo-ptc-') as directory:
        directory = Path(directory)
        reference = 'PTC-ADAPT-Self-Test-Program.tsv'
        shutil.copy2(source/reference, directory/reference)
        with (source/'PTC-ADAPT-Self-Test-Program.lvdc8').open('rb') as inp:
            result = subprocess.run([sys.executable, str(assembler), '--ptc', '--past-bugs', reference],
                cwd=directory, stdin=inp, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=60)
        listing = result.stdout.decode(errors='replace')
        output.mkdir(parents=True, exist_ok=True)
        (output/'ptc-assembly-listing.txt').write_text(listing, encoding='utf-8')
        if result.returncode: raise ValueError('PTC assembler returned ' + str(result.returncode))
        report['comparison'] = check_listing(listing)
        report['generated_sha256'] = {}
        for name in ('yaASM.tsv', 'yaASM.src', 'yaASM.sym'):
            data = (directory/name).read_bytes()
            if not data: raise ValueError('Empty assembler output: ' + name)
            report['generated_sha256'][name] = hashlib.sha256(data).hexdigest()
            # Separate diagnostic artifacts; never replace the AS-512 image.
            (output/('PTC-'+name)).write_bytes(data)
        report['passed'] = True
    (output/'ptc-assembly.json').write_text(json.dumps(report, indent=2)+'\n', encoding='utf-8')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT/'validation/ptc')
    args = parser.parse_args()
    try:
        validate(args.output)
    except Exception as exc:
        args.output.mkdir(parents=True, exist_ok=True)
        (args.output/'ptc-assembly.json').write_text(json.dumps({'passed': False,
            'ptc_self_test_passed': False, 'full_mission_validated': False, 'error': str(exc)}, indent=2)+'\n')
        print('FAIL: ' + str(exc)); return 1
    print('PASS: archived PTC assembly matches reference; execution not validated')
    return 0


if __name__ == '__main__': raise SystemExit(main())

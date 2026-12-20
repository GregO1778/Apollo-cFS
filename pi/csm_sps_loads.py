"""Published Apollo 17 SPS/TVC subset, transported by original P27/V71.

This is not a complete E-load. Historical actuator trims are intentionally
excluded: the estimated bench places nominal thrust through its own COM.
"""
import hashlib,json
from pathlib import Path
from agc_p27 import apply_block

ROOT=Path(__file__).resolve().parent
PDF_SHA256='6b1a450e6af9ce2c43c801f5bf50ec6f9c4fbd585599c078d953b4eea11b67a1'
EXPECTED=[('1763',['01547','02101','01606']),
          ('3013',['00100','00123','00175','17433','04500','00334','01000','00232'])]

def catalog(root=ROOT):
    root=Path(root)
    data=json.loads((root/'references/apollo17-cm-sps-parameters.json').read_text())
    if data['program']!='Artemis072' or [(b['address_octal'],b['words_octal']) for b in data['blocks']]!=EXPECTED:
        raise ValueError('Unverified SPS/TVC catalog words or program')
    source=data['source']
    if source['file']!='Apollo17-CM-final-eload.pdf' or source['sha256']!=PDF_SHA256:
        raise ValueError('Unverified SPS/TVC source identity')
    if hashlib.sha256((root/'references'/source['file']).read_bytes()).hexdigest()!=PDF_SHA256:
        raise ValueError('Apollo 17 SPS/TVC source PDF changed')
    return data

def load(computer):
    if computer.program!='Artemis072':
        raise ValueError('Apollo 17 CM SPS loads require pinned Artemis072')
    data=catalog()
    reports=[apply_block(computer,int(b['address_octal'],8),[int(w,8) for w in b['words_octal']]) for b in data['blocks']]
    return dict(passed=all(r['passed'] for r in reports),source=data['source'],updates=reports,
                excluded_historical_trim=data['excluded_historical_trim'],complete_mission_initialization=False)

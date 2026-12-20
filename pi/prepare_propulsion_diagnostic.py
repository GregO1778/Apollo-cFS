"""Prepare a NEW isolated cFS runtime copy with a synthetic AGC diagnostic rope.

Never modifies the supplied flight runtime. Do not run it beside another bridge
owner: the copied runtime uses the same loopback ports as the normal runtime.
"""
import argparse,hashlib,json,shutil
from pathlib import Path
from propulsion_acceptance import image_bytes

def prepare(source,destination,*,diagnostic_image=None,profile='SYNTHETIC ACTUATOR DIAGNOSTIC — NOT LUMINARY FLIGHT SOFTWARE'):
    source=Path(source).resolve();destination=Path(destination).resolve()
    if destination.exists() or destination==source or source in destination.parents:raise ValueError('Choose a new destination outside the flight runtime')
    image=source/'cf/Luminary210.bin'
    if not (source/'core-cpu1').is_file() or not image.is_file():raise ValueError('Expected installed cpu1 runtime with Luminary image')
    original=hashlib.sha256(image.read_bytes()).hexdigest()
    raw=image_bytes() if diagnostic_image is None else diagnostic_image
    if not isinstance(raw,bytes) or len(raw)!=36*1024*2:raise ValueError('Complete diagnostic rope image required')
    shutil.copytree(source,destination)
    (destination/'cf/Luminary210.bin').write_bytes(raw)
    report=dict(profile=profile,source_runtime=str(source),original_luminary_sha256=original,
        diagnostic_sha256=hashlib.sha256(raw).hexdigest(),full_mission_validated=False)
    (destination/'DIAGNOSTIC-PROFILE.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
    if hashlib.sha256(image.read_bytes()).hexdigest()!=original:raise ValueError('Source runtime image changed during preparation')
    return report

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('source');p.add_argument('destination');a=p.parse_args();print(json.dumps(prepare(a.source,a.destination),indent=2))

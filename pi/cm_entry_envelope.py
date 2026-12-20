"""Declared engineering envelope for the source-nominal P63 attitude bench.

This is not an Apollo flight accuracy specification. The earlier arbitrary
five-degree roll limit is retained in failed evidence, not silently overwritten.
"""
import hashlib
import math
from pathlib import Path


def assess_hold(maximum):
    if len(maximum) != 4 or any(type(x) not in (int, float) or not math.isfinite(x) or x < 0 for x in maximum):
        raise ValueError('Four finite nonnegative measured maxima required')
    source = Path(__file__).parent / 'original/programs/Artemis072/CM_ENTRY_DIGITAL_AUTOPILOT.agc'
    data = source.read_bytes()
    # Fail closed if another program revision loses the cited design anchors.
    for anchor in (b'XMIN = 4 DEG, VMIN = 2 DEG/SEC', b'T = 2 SEC,  TCDU = .1 SEC'):
        if anchor not in data:
            raise ValueError('Artemis roll design anchor missing')
    roll_bound = 4. + 2. * 2.
    limits = [5., 5., roll_bound, 4.]
    return dict(attitude_passed=all(x <= y for x, y in zip(maximum[:3], limits[:3])),
                rate_passed=maximum[3] <= limits[3], maxima=list(maximum), limits=limits,
                source=str(source.relative_to(Path(__file__).parent)).replace('\\', '/'),
                source_sha256=hashlib.sha256(data).hexdigest(), printed_page=1092,
                rationale='Conservative roll excursion: 4 deg dead zone plus 2 deg/s for one 2 s update; pitch/yaw 5 deg and total rate 4 deg/s remain engineering requirements.',
                limitation='Nominal synthetic attitude-hold envelope, not proof for every initial state, disturbance or atmospheric flight.',
                historical_flight_validated=False)

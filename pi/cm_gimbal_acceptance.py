"""Kinematic CM sensor fixture verifying original Artemis gimbal warnings.

This moves the fixture, not a controlled flight trajectory. Only original
channel inputs and CDU pulses are supplied; no erasable memory writes.
"""
import argparse,hashlib,json,math
from pathlib import Path
from original_runtime import Computer
from cm_entry_configuration import configuration
from csm_navigation import CsmNavigation
from saturn_navigation_acceptance import model_source_identity


def run(computer=None):
    c=computer or Computer('Artemis072');c.command(dict(command='wire_enable'))
    nav=CsmNavigation(configuration()['navigation']);raw=c.advance
    frames=0;digest=hashlib.sha256();samples=[];sources=model_source_identity()
    def advance(seconds,ceil_boundary=False):
        nonlocal frames
        for _ in range(round(seconds/.02)):
            raw(.02,ceil_boundary=True)
            rows=c.command(dict(command='wire_drain'))['frames'];frames+=len(rows)
            for row in rows:
                digest.update((json.dumps(row,sort_keys=True,separators=(',',':'))+'\n').encode())
                nav.consume(row['address'],row['value'])
    c.advance=advance
    def keys(seq):
        for k in seq:c.command(dict(command='key',key={'V':'VERB','N':'NOUN','E':'ENTER','R':'RSET'}.get(k,k)))
        advance(2)
    def sample(angle):
        s=c.status();row=dict(degrees=angle,channel12=s['channel12'],relays=s['relays'],
                             cdu=s['sensors']['cdu'],gimbal_lock_lamp=bool(s['relays'][12]&0o40))
        samples.append(row);return row
    try:
        advance(2);keys('RV37E00E');c.lib.cpu_input(0o30,0o37777&~0o20400);advance(110)
        sample(0.)
        for target in (65.,75.,65.,86.):
            angle=math.radians(target);q=[math.cos(angle/2),0,0,math.sin(angle/2)]
            # Quantized, rate-bounded physical CDU conversion; at most128
            # counts per20 ms, followed by original480 ms monitor settling.
            for _ in range(100):
                for axis,n in enumerate(nav.cdu_pulses(q,.02)):
                    for _ in range(abs(n)):
                        if c.lib.cpu_pulse(0o32+axis,0o21 if n>=0 else 0o23):raise ValueError('CDU pulse rejected')
                advance(.02)
            sample(target)
        checks=dict(normal_below_70=not samples[1]['gimbal_lock_lamp'],
                    warning_above_70=samples[2]['gimbal_lock_lamp'],
                    warning_clears=samples[2]['gimbal_lock_lamp'] and not samples[3]['gimbal_lock_lamp'],
                    original_recovery_above_85=bool(samples[4]['channel12']&0o10) and samples[4]['gimbal_lock_lamp'],
                    unchanged_sources=sources==model_source_identity())
        return dict(passed=all(checks.values()),checks=checks,samples=samples,output_frames=frames,
                    output_sha256=digest.hexdigest(),source_sha256=sources,
                    historical_flight_validated=False,fixture='Kinematic CM gimbal monitor; not flight execution')
    except Exception as error:
        return dict(passed=False,error=str(error),samples=samples)
    finally:c.advance=raw


if __name__=='__main__':
    a=argparse.ArgumentParser();a.add_argument('--output',type=Path,required=True);args=a.parse_args()
    r=run();args.output.write_text(json.dumps(r,indent=2)+'\n')
    print(json.dumps({k:v for k,v in r.items() if k not in ('source_sha256','samples')}))
    raise SystemExit(not r['passed'])
